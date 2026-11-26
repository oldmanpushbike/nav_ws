// Copyright 2026
// Ported from deepglint/FAST_LIO_LOCALIZATION_HUMANOID (Apache-2.0).
//
// ROS 2 localization node: aligns the live FAST-LIO scan against an offline
// point cloud map, using the robot's odometry only as a prior.
//
//   in : odometry_topic      (nav_msgs/Odometry)    FAST-LIO base_link -> odom
//        scan_topic          (sensor_msgs/PointCloud2) registered scan
//   out: /map_to_odom        (nav_msgs/Odometry)   corrected map -> camera_init
//        /localization_3d    (geometry_msgs/PoseStamped)
//        /localization_status (std_msgs/String)   JSON, same schema as before
//
// Compared with the original ROS 1 implementation this node:
//   * reuses registrationMultiScaleIcp with scales {1, 4, 6}
//   * keeps the two-stage acceptance threshold (_init vs regular)
//   * keeps the 1-D Kalman filter on the map->odom translation
//   * publishes the JSON status consumed by the workbench

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include <open3d/geometry/PointCloud.h>
#include <open3d/geometry/BoundingVolume.h>
#include <open3d/io/PointCloudIO.h>
#include <open3d/pipelines/registration/Registration.h>
#include "open3d_loc/registration.hpp"

namespace open3d_loc
{

// Simple 1-D Kalman filter used to smooth the map->odom translation.
class Kalman1D
{
public:
  void init(double process_var, double meas_var, double initial, double estimate_var)
  {
    q_ = process_var;
    r_ = meas_var;
    x_ = initial;
    p_ = estimate_var;
    initialized_ = true;
  }

  double update(double measurement)
  {
    if (!initialized_) {
      x_ = measurement;
      return x_;
    }
    // Predict
    p_ += q_;
    // Update
    const double k = p_ / (p_ + r_);
    x_ += k * (measurement - x_);
    p_ *= (1.0 - k);
    return x_;
  }

  double value() const {return x_;}
  bool initialized() const {return initialized_;}

private:
  double q_ {0.001};
  double r_ {0.002};
  double x_ {0.0};
  double p_ {1.0};
  bool initialized_ {false};
};

struct StatusJson
{
  bool accepted {false};
  double fitness {0.0};
  double threshold {0.0};
  double rmse {0.0};
  double stamp {0.0};
  std::string reason;
  std::optional<Eigen::Matrix4d> transform;
};

class Open3dLocNode : public rclcpp::Node
{
public:
  Open3dLocNode()
  : Node("open3d_loc")
  {
    map_path_ = declare_parameter<std::string>("map_path", "");
    odom_topic_ = declare_parameter<std::string>("odometry_topic", "/Odometry");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/cloud_registered");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "camera_init");

    voxel_size_ = declare_parameter<double>("voxel_size", 0.3);
    max_points_source_ = declare_parameter<int>("max_points_source", 50000);
    max_points_target_ = declare_parameter<int>("max_points_target", 200000);
    loc_period_ = declare_parameter<double>("loc_period", 1.0);

    threshold_init_ = declare_parameter<double>("threshold_fitness_init", 0.6);
    threshold_regular_ = declare_parameter<double>("threshold_fitness", 0.8);
    max_correction_translation_ = declare_parameter<double>(
      "max_correction_translation", 0.6);
    max_correction_angle_deg_ = declare_parameter<double>(
      "max_correction_angle_deg", 12.0);
    init_pose_ = {
      declare_parameter<double>("init_x", 0.0),
      declare_parameter<double>("init_y", 0.0),
      declare_parameter<double>("init_z", 0.0),
      declare_parameter<double>("init_roll", 0.0),
      declare_parameter<double>("init_pitch", 0.0),
      declare_parameter<double>("init_yaw", 0.0),
    };

    kf_x_ = declare_parameter<std::vector<double>>("kf/x", {0.001, 0.002});
    kf_y_ = declare_parameter<std::vector<double>>("kf/y", {0.001, 0.005});
    kf_z_ = declare_parameter<std::vector<double>>("kf/z", {0.00001, 0.04});

    stale_timeout_ = declare_parameter<double>("stale_timeout", 3.0);

    if (map_path_.empty()) {
      throw std::runtime_error("map_path parameter is required (offline PCD/PLY map)");
    }

    loadMap();
    last_icp_finished_ = now();

    status_pub_ = create_publisher<std_msgs::msg::String>(
      "/workbench/localization_status", 10);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/localization_3d", 10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/map_to_odom", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    const auto sensor_qos = rclcpp::SensorDataQoS();
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, sensor_qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {onOdom(msg);});
    scan_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      scan_topic_, sensor_qos,
      [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {onScan(msg);});

    const auto period = std::chrono::duration<double>(std::max(0.1, loc_period_));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      [this]() {localizeOnce();});

    RCLCPP_INFO(
      get_logger(),
      "open3d_loc started. map=%s voxel=%.2f period=%.2fs thr_init=%.2f thr=%.2f",
      map_path_.c_str(), voxel_size_, loc_period_, threshold_init_, threshold_regular_);
  }

private:
  // ---------------------------------------------------------------- map load
  void loadMap()
  {
    map_raw_ = std::make_shared<open3d::geometry::PointCloud>();
    if (!open3d::io::ReadPointCloud(map_path_, *map_raw_)) {
      throw std::runtime_error("failed to read map: " + map_path_);
    }
    if (map_raw_->IsEmpty()) {
      throw std::runtime_error("map is empty: " + map_path_);
    }
    map_raw_ = std::make_shared<open3d::geometry::PointCloud>(
      map_raw_->RemoveNonFinitePoints(true, true));
    // Normals are required by point-to-plane ICP.
    map_raw_->EstimateNormals(
      open3d::geometry::KDTreeSearchParamHybrid(voxel_size_ * 2, 30));
    map_raw_->OrientNormalsToAlignWithDirection();

    RCLCPP_INFO(
      get_logger(), "map loaded: %zu points", map_raw_->points_.size());
  }

  // ------------------------------------------------------------------- input
  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    odom_ = *msg;
    has_odom_ = true;
    odom_received_at_ = now();
  }

  void onScan(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    auto cloud = std::make_shared<open3d::geometry::PointCloud>();
    sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");
    std::vector<Eigen::Vector3d> points;
    points.reserve(msg->width * msg->height);
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
      const float x = *it_x, y = *it_y, z = *it_z;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      points.emplace_back(x, y, z);
    }
    cloud->points_ = std::move(points);

    std::lock_guard<std::mutex> lock(mutex_);
    scan_ = cloud;
    has_scan_ = true;
    scan_received_at_ = now();
  }

  // --------------------------------------------------------------- utilities
  static Eigen::Matrix4d poseToMatrix(const geometry_msgs::msg::Pose & pose)
  {
    Eigen::Matrix4d out = Eigen::Matrix4d::Identity();
    Eigen::Quaterniond q(
      pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
    q.normalize();
    out.block<3, 3>(0, 0) = q.toRotationMatrix();
    out(0, 3) = pose.position.x;
    out(1, 3) = pose.position.y;
    out(2, 3) = pose.position.z;
    return out;
  }

  static double rotationAngleDeg(const Eigen::Matrix4d & delta)
  {
    const double trace = delta.block<3, 3>(0, 0).trace();
    const double c = std::clamp((trace - 1.0) / 2.0, -1.0, 1.0);
    return std::acos(c) * 180.0 / M_PI;
  }

  Eigen::Matrix4d initialGuess() const
  {
    // Same convention as the previous Python node: map -> odom.
    if (!std::isnan(init_pose_[0])) {
      Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
      const double roll = init_pose_[3] * M_PI / 180.0;
      const double pitch = init_pose_[4] * M_PI / 180.0;
      const double yaw = init_pose_[5] * M_PI / 180.0;
      m.block<3, 3>(0, 0) =
        (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
      m(0, 3) = init_pose_[0];
      m(1, 3) = init_pose_[1];
      m(2, 3) = init_pose_[2];
      return m;
    }
    return Eigen::Matrix4d::Identity();
  }

  // -------------------------------------------------------------- main loop
  void localizeOnce()
  {
    PointCloudPtr scan;
    nav_msgs::msg::Odometry odom;
    rclcpp::Time scan_stamp;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!has_odom_ || !has_scan_ || !scan_ || scan_->IsEmpty()) {
        // Name the missing input so a QoS / topic mismatch is obvious from the
        // log instead of showing a generic "waiting" message forever.
        std::string missing;
        if (!has_odom_) {missing += "odometry ";}
        if (!has_scan_) {missing += "scan ";}
        else if (!scan_ || scan_->IsEmpty()) {missing += "scan-empty ";}
        publishStatus(false, 0.0, 0.0, "等待新鲜点云和里程计（缺: " + missing + "）");
        return;
      }
      // A stale scan (FAST-LIO skipped frames) must not be matched: the result
      // would be a bogus low fitness and would be misreported as "lost".
      const double scan_age = (now() - scan_received_at_).seconds();
      const double odom_age = (now() - odom_received_at_).seconds();
      // While a slow ICP pass is running, the last scan naturally ages; only
      // treat it as stale when we were idle long enough to expect a new frame.
      const double idle = (now() - last_icp_finished_).seconds();
      if (idle > stale_timeout_ && (scan_age > stale_timeout_ || odom_age > stale_timeout_)) {
        publishStatus(false, 0.0, 0.0,
          "点云/里程计停滞 " + std::to_string(std::max(scan_age, odom_age)).substr(0, 4) +
          "s（跳过本轮 ICP，保持上次位姿）");
        return;
      }
      scan = scan_;
      odom = odom_;
      scan_stamp = scan_received_at_;
    }

    // Odometry pose in the odom frame (base_link -> odom).
    const Eigen::Matrix4d T_base_odom = poseToMatrix(odom.pose.pose);

    // Current guess for map -> odom.
    Eigen::Matrix4d T_map_odom = T_map_odom_;
    if (!initialized_) {
      T_map_odom = initialGuess();
    }

    // Target: map cropped around the current estimated position.
    const Eigen::Vector3d guess_pos = (T_map_odom * T_base_odom).block<3, 1>(0, 3);
    auto target = cropAround(map_raw_, guess_pos);
    if (target->points_.size() > static_cast<std::size_t>(max_points_target_)) {
      target = target->RandomDownSample(
        static_cast<double>(max_points_target_) / target->points_.size());
    }

    // Source: live scan in the odom frame, transformed by the current guess.
    auto source = scan;
    if (source->points_.size() > static_cast<std::size_t>(max_points_source_)) {
      source = source->RandomDownSample(
        static_cast<double>(max_points_source_) / source->points_.size());
    }

    if (target->points_.size() < 100 || source->points_.size() < 100) {
      publishStatus(false, 0.0, 0.0, "有效点数不足");
      return;
    }

    // Multi-scale ICP, coarse -> fine. Scales mirror the reference
    // implementation {1, 4, 6}: the largest scale is applied first internally.
    //
    // The scan is in the odom frame while the map crop is in the map frame, so
    // the transform that already aligns them is T_map_odom. Passing it as the
    // initial guess is what makes this work; the reference Python version does
    // the same (initial=pose_estimation). Without it ICP starts from identity
    // and only converges by accident when the two frames nearly coincide.
    const Eigen::Matrix4d icp = registrationMultiScaleIcp(
      source, target, voxel_size_, 1, {1.0, 4.0, 6.0}, T_map_odom);
    const Eigen::Matrix4d refined = icp * T_map_odom;

    // Score against the dense crop so the number is comparable across scales.
    const auto eval = registrationEvaluate(source, target, voxel_size_, refined);
    const double fitness = eval.fitness_;
    const double rmse = eval.inlier_rmse_;

    const Eigen::Matrix4d delta = refined * T_map_odom.inverse();
    const double trans_jump = delta.block<3, 1>(0, 3).norm();
    const double angle_jump = rotationAngleDeg(delta);

    last_icp_finished_ = now();
    const double threshold = initialized_ ? threshold_regular_ : threshold_init_;
    // A value <= 0 disables that clamp, matching the reference Python node which
    // only checked fitness. Useful while the initial guess is still rough: ICP
    // is often able to walk several metres to the right spot, and a tight clamp
    // rejects exactly the cases that would have converged.
    const bool trans_ok =
      max_correction_translation_ <= 0.0 || trans_jump <= max_correction_translation_;
    const bool angle_ok =
      max_correction_angle_deg_ <= 0.0 || angle_jump <= max_correction_angle_deg_;
    const bool ok = std::isfinite(refined.sum()) && fitness > threshold && trans_ok && angle_ok;

    if (ok) {
      // Smooth the translation with a 1-D Kalman filter per axis.
      Eigen::Matrix4d smoothed = refined;
      if (!kf_x_.empty() && kf_x_.size() >= 2) {
        if (!kf_ready_) {
          kf_xf_.init(kf_x_[0], kf_x_[1], refined(0, 3), 1.0);
          kf_yf_.init(kf_y_[0], kf_y_[1], refined(1, 3), 1.0);
          kf_zf_.init(kf_z_[0], kf_z_[1], refined(2, 3), 1.0);
          kf_ready_ = true;
        } else {
          smoothed(0, 3) = kf_xf_.update(refined(0, 3));
          smoothed(1, 3) = kf_yf_.update(refined(1, 3));
          smoothed(2, 3) = kf_zf_.update(refined(2, 3));
        }
      }
      T_map_odom_ = smoothed;
      initialized_ = true;
      publishTransform(smoothed, scan_stamp, odom.header.frame_id);
      publishStatus(true, fitness, rmse, "原始密度验证通过", &smoothed);
      RCLCPP_INFO(
        get_logger(), "ICP ok: fitness=%.3f rmse=%.3f jump=%.2fm/%.1fdeg",
        fitness, rmse, trans_jump, angle_jump);
    } else {
      // Say exactly which gate failed: fitness, translation jump or angle jump.
      std::string why = "被拒：";
      if (fitness <= threshold) {
        why += "fitness " + std::to_string(fitness).substr(0, 5) +
          " <= " + std::to_string(threshold).substr(0, 4);
      } else if (!trans_ok) {
        why += "修正平移 " + std::to_string(trans_jump).substr(0, 4) + "m > " +
          std::to_string(max_correction_translation_).substr(0, 4) + "m（初值偏离较大？）";
      } else if (!angle_ok) {
        why += "修正旋转 " + std::to_string(angle_jump).substr(0, 4) + "deg > " +
          std::to_string(max_correction_angle_deg_).substr(0, 4) + "deg（朝向初值偏差？）";
      } else {
        why += "位姿非有限值";
      }
      why += " (rmse=" + std::to_string(rmse).substr(0, 5) + ")";
      publishStatus(false, fitness, rmse, why);
      RCLCPP_WARN(
        get_logger(), "%s fitness=%.3f rmse=%.3f jump=%.2fm/%.1fdeg",
        why.c_str(), fitness, rmse, trans_jump, angle_jump);
    }
  }

  PointCloudPtr cropAround(
    const PointCloudPtr & cloud,
    const Eigen::Vector3d & center) const
  {
    open3d::geometry::OrientedBoundingBox obb;
    obb.center_ = center;
    obb.R_ = Eigen::Matrix3d::Identity();
    obb.extent_ = Eigen::Vector3d(crop_extent_, crop_extent_, crop_extent_z_);
    return cloud->Crop(obb);
  }

  // ---------------------------------------------------------------- publish
  void publishTransform(
    const Eigen::Matrix4d & T_map_odom,
    const rclcpp::Time & stamp,
    const std::string & odom_child)
  {
    Eigen::Quaterniond q(T_map_odom.block<3, 3>(0, 0));
    q.normalize();

    nav_msgs::msg::Odometry odom_msg;
    odom_msg.header.stamp = stamp;
    odom_msg.header.frame_id = map_frame_;
    odom_msg.child_frame_id = odom_frame_.empty() ? odom_child : odom_frame_;
    odom_msg.pose.pose.position.x = T_map_odom(0, 3);
    odom_msg.pose.pose.position.y = T_map_odom(1, 3);
    odom_msg.pose.pose.position.z = T_map_odom(2, 3);
    odom_msg.pose.pose.orientation.x = q.x();
    odom_msg.pose.pose.orientation.y = q.y();
    odom_msg.pose.pose.orientation.z = q.z();
    odom_msg.pose.pose.orientation.w = q.w();
    odom_pub_->publish(odom_msg);

    geometry_msgs::msg::TransformStamped tf;
    tf.header = odom_msg.header;
    tf.child_frame_id = odom_msg.child_frame_id;
    tf.transform.translation.x = odom_msg.pose.pose.position.x;
    tf.transform.translation.y = odom_msg.pose.pose.position.y;
    tf.transform.translation.z = odom_msg.pose.pose.position.z;
    tf.transform.rotation = odom_msg.pose.pose.orientation;
    tf_broadcaster_->sendTransform(tf);
  }

  void publishStatus(
    bool accepted, double fitness, double rmse, const std::string & reason,
    const Eigen::Matrix4d * transform = nullptr)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = now();
    pose.header.frame_id = map_frame_;

    std::string json = "{\"accepted\":";
    json += accepted ? "true" : "false";
    json += ",\"fitness\":" + std::to_string(fitness);
    json += ",\"rmse\":" + std::to_string(rmse);
    json += ",\"threshold\":" + std::to_string(
      initialized_ ? threshold_regular_ : threshold_init_);
    json += ",\"stamp\":" + std::to_string(now().seconds());
    json += ",\"reason\":\"" + reason + "\"";
    if (transform) {
      json += ",\"transform\":[";
      for (int r = 0; r < 4; ++r) {
        json += r ? "," : "";
        json += "[";
        for (int c = 0; c < 4; ++c) {
          json += c ? "," : "";
          json += std::to_string((*transform)(r, c));
        }
        json += "]";
      }
      json += "]";
    }
    json += "}";

    std_msgs::msg::String msg;
    msg.data = json;
    status_pub_->publish(msg);

    if (transform) {
      pose.pose.position.x = (*transform)(0, 3);
      pose.pose.position.y = (*transform)(1, 3);
      pose.pose.position.z = (*transform)(2, 3);
      const Eigen::Quaterniond q(transform->block<3, 3>(0, 0));
      pose.pose.orientation.x = q.x();
      pose.pose.orientation.y = q.y();
      pose.pose.orientation.z = q.z();
      pose.pose.orientation.w = q.w();
      pose_pub_->publish(pose);
    }
  }

  // -------------------------------------------------------------- parameters
  std::string map_path_;
  std::string odom_topic_;
  std::string scan_topic_;
  std::string map_frame_;
  std::string odom_frame_;

  double voxel_size_ {0.3};
  int max_points_source_ {50000};
  int max_points_target_ {200000};
  double loc_period_ {1.0};
  double stale_timeout_ {3.0};

  double threshold_init_ {0.6};
  double threshold_regular_ {0.8};
  double max_correction_translation_ {0.6};
  double max_correction_angle_deg_ {12.0};
  std::vector<double> init_pose_;
  std::vector<double> kf_x_, kf_y_, kf_z_;

  double crop_extent_ {40.0};
  double crop_extent_z_ {20.0};

  // ---------------------------------------------------------------- runtime
  PointCloudPtr map_raw_;
  PointCloudPtr scan_;
  nav_msgs::msg::Odometry odom_;
  bool has_odom_ {false};
  bool has_scan_ {false};
  rclcpp::Time odom_received_at_;
  rclcpp::Time scan_received_at_;
  rclcpp::Time last_icp_finished_;

  Eigen::Matrix4d T_map_odom_ {Eigen::Matrix4d::Identity()};
  bool initialized_ {false};

  Kalman1D kf_xf_, kf_yf_, kf_zf_;
  bool kf_ready_ {false};

  std::mutex mutex_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace open3d_loc

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<open3d_loc::Open3dLocNode>());
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(rclcpp::get_logger("open3d_loc"), "startup failed: %s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
