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
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#ifdef _OPENMP
#include <omp.h>
#endif

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "sensor_msgs/msg/imu.hpp"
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
#include "open3d_loc/initial_alignment.hpp"
#include "open3d_loc/gravity_initializer.hpp"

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
    omp_threads_ = std::max<int>(1, declare_parameter<int>("omp_threads", 2));
#ifdef _OPENMP
    omp_set_num_threads(omp_threads_);
#endif
    map_path_ = declare_parameter<std::string>("map_path", "");
    odom_topic_ = declare_parameter<std::string>("odometry_topic", "/Odometry");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/cloud_registered");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "camera_init");
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/livox/imu");
    gravity_alignment_ = declare_parameter<bool>("gravity_alignment", true);
    gravity_min_samples_ = std::max<int>(10, declare_parameter<int>("gravity_min_samples", 50));
    gravity_initializer_ = GravityInitializer(gravity_min_samples_);
    init_confirmations_ = std::max<int>(1, declare_parameter<int>("init_confirmations", 3));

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
    max_init_translation_ = declare_parameter<double>("max_init_translation", 3.0);
    max_init_angle_deg_ = declare_parameter<double>("max_init_angle_deg", 25.0);
    max_inlier_rmse_ = declare_parameter<double>("max_inlier_rmse", 0.25);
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

    status_pub_ = create_publisher<std_msgs::msg::String>(
      "/workbench/localization_status", 10);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/localization_3d", 10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/map_to_odom", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // Sensor reception and queued initial-pose requests must continue during ICP.
    // Only the timer mutates registration state; request generations invalidate
    // an in-flight result before it can be accepted.
    sensor_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions sensor_options;
    sensor_options.callback_group = sensor_group_;
    const auto sensor_qos = rclcpp::SensorDataQoS();
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, sensor_qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {onOdom(msg);}, sensor_options);
    scan_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      scan_topic_, sensor_qos,
      [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {onScan(msg);}, sensor_options);

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, sensor_qos,
      [this](const sensor_msgs::msg::Imu::SharedPtr msg) {onImu(msg);}, sensor_options);
    initial_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10,
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        onInitialPose(msg);
      }, sensor_options);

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
    // Cache the finest registration resolution once. Re-cropping/re-voxelizing
    // hundreds of thousands of dense map points every second wastes CPU;
    // registrationEvaluate already scores at this same resolution.
    map_raw_ = map_raw_->VoxelDownSample(voxel_size_);
    // Normals are estimated on each voxelized crop inside multi-scale ICP.

    RCLCPP_INFO(
      get_logger(), "map loaded: %zu points", map_raw_->points_.size());
  }

  // ------------------------------------------------------------------- input
  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    if (msg->header.frame_id != odom_frame_ || !poseToMatrix(msg->pose.pose).allFinite()) {
      std::lock_guard<std::mutex> lock(mutex_);
      has_odom_ = false;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "invalid odometry frame or pose");
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    odom_ = *msg;
    has_odom_ = true;
    odom_received_at_ = now();
  }

  void onScan(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (msg->header.frame_id != odom_frame_) {
      std::lock_guard<std::mutex> lock(mutex_);
      has_scan_ = false;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "scan is not in configured odometry frame");
      return;
    }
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
    scan_stamp_ = rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type());
  }

  void onImu(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    if (!gravity_alignment_) {return;}
    const Eigen::Vector3d accel(msg->linear_acceleration.x,
      msg->linear_acceleration.y, msg->linear_acceleration.z);
    const Eigen::Vector3d gyro(msg->angular_velocity.x,
      msg->angular_velocity.y, msg->angular_velocity.z);
    std::lock_guard<std::mutex> lock(mutex_);
    if (up_odom_ || !has_odom_) {return;}
    const auto pose = poseToMatrix(odom_.pose.pose);
    up_odom_ = gravity_initializer_.add(accel, gyro, pose.block<3, 3>(0, 0),
      (now() - odom_received_at_).seconds());
    if (!up_odom_) {return;}
    RCLCPP_INFO(get_logger(), "gravity initialized in %s: up=[%.4f %.4f %.4f]",
      odom_frame_.c_str(), up_odom_->x(), up_odom_->y(), up_odom_->z());
  }

  void onInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    if (msg->header.frame_id != map_frame_) {
      RCLCPP_WARN(get_logger(), "initial pose must be in map frame");
      return;
    }
    const auto requested = poseToMatrix(msg->pose.pose);
    if (!requested.allFinite()) {return;}
    std::lock_guard<std::mutex> lock(mutex_);
    pending_pose_ = requested;
    ++initial_request_generation_;
    // Do not mutate the timer's ICP/filter state from the sensor worker.
    std_msgs::msg::String status;
    status.data = "{\"accepted\":false,\"algorithm\":\"gravity_initialized_icp_v2\","
      "\"reason\":\"已接收新初值，等待重新定位\"}";
    status_pub_->publish(status);
  }

  // --------------------------------------------------------------- utilities
  static Eigen::Matrix4d poseToMatrix(const geometry_msgs::msg::Pose & pose)
  {
    Eigen::Matrix4d out = Eigen::Matrix4d::Identity();
    Eigen::Quaterniond q(
      pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
    if (!q.coeffs().allFinite() || q.norm() < 1e-8) {
      return Eigen::Matrix4d::Constant(std::numeric_limits<double>::quiet_NaN());
    }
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

  Eigen::Matrix4d initialGuess(const Eigen::Matrix4d & odom_body) const
  {
    // Web/ROS poses are radians and describe the current IMU/body position and
    // horizontal heading in map, NOT a map<-camera_init transform.
    const auto desired = requested_pose_.value_or(poseFromRpy(
      init_pose_[0], init_pose_[1], init_pose_[2], init_pose_[3], init_pose_[4], init_pose_[5]));
    return initialMapToOdom(desired, odom_body,
      gravity_alignment_ ? up_odom_ : std::nullopt);
  }

  // -------------------------------------------------------------- main loop
  void localizeOnce()
  {
#ifdef _OPENMP
    // OpenMP settings are thread-local; also apply them on the executor worker.
    omp_set_num_threads(omp_threads_);
#endif
    const auto compute_started = std::chrono::steady_clock::now();
    PointCloudPtr scan;
    nav_msgs::msg::Odometry odom;
    rclcpp::Time scan_stamp;
    uint64_t request_generation;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      request_generation = initial_request_generation_;
      if (pending_pose_) {
        requested_pose_ = pending_pose_;
        pending_pose_.reset();
        initialized_ = false;
        guess_ready_ = false;
        kf_ready_ = false;
        init_hits_ = 0;
        last_init_candidate_.reset();
        preview_transform_.reset();
        last_compute_ms_ = 0.0;
        last_processed_stamp_ns_ = -1;
      }
      if (!has_odom_ || !has_scan_ || !scan_ || scan_->IsEmpty()) {
        init_hits_ = 0;
        last_init_candidate_.reset();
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
      // Input freshness is required even when the previous ICP pass was slow.
      if (scan_age > stale_timeout_ || odom_age > stale_timeout_) {
        init_hits_ = 0;
        last_init_candidate_.reset();
        publishStatus(false, 0.0, 0.0,
          "点云/里程计停滞 " + std::to_string(std::max(scan_age, odom_age)).substr(0, 4) +
          "s（跳过本轮 ICP，保持上次位姿）");
        return;
      }
      scan = scan_;
      odom = odom_;
      scan_stamp = scan_stamp_;
      if (gravity_alignment_ && !up_odom_) {
        publishStatus(false, 0.0, 0.0, "等待静止 IMU 重力初始化，请保持机器人静止");
        return;
      }
      if (scan_stamp.nanoseconds() == last_processed_stamp_ns_) {return;}
      last_processed_stamp_ns_ = scan_stamp.nanoseconds();
    }

    // Current IMU/body pose in camera_init (T_camera_init_body).
    const Eigen::Matrix4d T_base_odom = poseToMatrix(odom.pose.pose);

    // Current guess for map -> odom.
    if (!guess_ready_) {
      try {
        T_map_odom_ = initialGuess(T_base_odom);
        preview_transform_ = T_map_odom_;
        guess_ready_ = true;
        publishStatus(false, 0.0, 0.0, "重力初值已生成，正在配准；扫描仅供预览");
      } catch (const std::exception & exc) {
        publishStatus(false, 0.0, 0.0, exc.what());
        return;
      }
    }
    const Eigen::Matrix4d T_map_odom = T_map_odom_;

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
      init_hits_ = 0;
      last_init_candidate_.reset();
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
    // registrationMultiScaleIcp already returns the full map<-odom transform.
    const Eigen::Matrix4d refined = icp;

    // Score against the dense crop so the number is comparable across scales.
    const auto eval = registrationEvaluate(source, target, voxel_size_, refined);
    const double fitness = eval.fitness_;
    const double rmse = eval.inlier_rmse_;
    last_compute_ms_ = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - compute_started).count();
    last_scan_age_ = (now() - scan_stamp).seconds();
    if (refined.allFinite() && fitness > 0.2 && std::isfinite(rmse) && rmse < 0.6) {
      preview_transform_ = refined;
    }

    const Eigen::Matrix4d delta = refined * T_map_odom.inverse();
    const Eigen::Vector3d corrected_position = (refined * T_base_odom).block<3, 1>(0, 3);
    const double trans_jump = (corrected_position - guess_pos).norm();
    const double angle_jump = rotationAngleDeg(delta);

    // A long computation must not turn an outdated scan into a fresh permit.
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (request_generation != initial_request_generation_) {
        publishStatus(false, 0.0, 0.0, "收到新初值，丢弃旧配准结果");
        return;
      }
      if ((now() - scan_stamp).seconds() > stale_timeout_ ||
        (now() - scan_received_at_).seconds() > stale_timeout_ ||
        (now() - odom_received_at_).seconds() > stale_timeout_)
      {
        init_hits_ = 0;
        last_init_candidate_.reset();
        publishStatus(false, fitness, rmse, "配准结果已过期，请检查计算负载或输入时效");
        return;
      }
    }
    const double threshold = initialized_ ? threshold_regular_ : threshold_init_;
    // A value <= 0 disables that clamp, matching the reference Python node which
    // only checked fitness. Useful while the initial guess is still rough: ICP
    // is often able to walk several metres to the right spot, and a tight clamp
    // rejects exactly the cases that would have converged.
    const double translation_limit = initialized_ ? max_correction_translation_ : max_init_translation_;
    const double angle_limit = initialized_ ? max_correction_angle_deg_ : max_init_angle_deg_;
    const bool trans_ok = translation_limit <= 0.0 || trans_jump <= translation_limit;
    const bool angle_ok = angle_limit <= 0.0 || angle_jump <= angle_limit;
    const bool rmse_ok = std::isfinite(rmse) && rmse <= max_inlier_rmse_;
    const bool ok = refined.allFinite() && std::isfinite(fitness) && fitness > threshold &&
      trans_ok && angle_ok && rmse_ok;

    if (ok && !initialized_) {
      if (last_init_candidate_) {
        const Eigen::Matrix4d change = refined * last_init_candidate_->inverse();
        const Eigen::Vector3d previous_position = (*last_init_candidate_ * T_base_odom).block<3, 1>(0, 3);
        if ((corrected_position - previous_position).norm() > 0.2 || rotationAngleDeg(change) > 3.0) {
          init_hits_ = 0;
        }
      }
      last_init_candidate_ = refined;
      ++init_hits_;
      if (init_hits_ < init_confirmations_) {
        publishStatus(false, fitness, rmse, "重定位候选验证中 " +
          std::to_string(init_hits_) + "/" + std::to_string(init_confirmations_));
        return;
      }
    } else if (!ok) {
      init_hits_ = 0;
      last_init_candidate_.reset();
    }

    if (ok) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (request_generation != initial_request_generation_) {return;}
      // Commit atomically with respect to a new /initialpose request.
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
      publishStatus(true, fitness, rmse, "多尺度配准与误差验证通过", &smoothed, threshold);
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
          std::to_string(translation_limit).substr(0, 4) + "m（初值偏离较大？）";
      } else if (!angle_ok) {
        why += "修正旋转 " + std::to_string(angle_jump).substr(0, 4) + "deg > " +
          std::to_string(angle_limit).substr(0, 4) + "deg（朝向初值偏差？）";
      } else if (!rmse_ok) {
        why += "配准误差过大或无效";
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
    const Eigen::Matrix4d * transform = nullptr, double evaluated_threshold = -1.0)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = now();
    pose.header.frame_id = map_frame_;

    std::string json = "{\"accepted\":";
    json += accepted ? "true" : "false";
    json += ",\"algorithm\":\"gravity_initialized_icp_v2\"";
    json += ",\"pipeline_revision\":\"cached_map_release_v3\"";
    json += std::string(",\"gravity_ready\":") + (!gravity_alignment_ || up_odom_ ? "true" : "false");
    if (up_odom_) {
      json += ",\"gravity_up_odom\":[" + std::to_string(up_odom_->x()) + "," +
        std::to_string(up_odom_->y()) + "," + std::to_string(up_odom_->z()) + "]";
    }
    json += ",\"fitness\":" + std::to_string(fitness);
    json += ",\"rmse\":" + std::to_string(rmse);
    json += ",\"compute_ms\":" + std::to_string(last_compute_ms_);
    json += ",\"scan_age\":" + std::to_string(last_scan_age_);
    json += ",\"threshold\":" + std::to_string(
      evaluated_threshold >= 0.0 ? evaluated_threshold :
      (initialized_ ? threshold_regular_ : threshold_init_));
    json += ",\"stamp\":" + std::to_string(now().seconds());
    json += ",\"reason\":\"" + reason + "\"";
    const auto append_matrix = [&json](const std::string & key, const Eigen::Matrix4d & matrix) {
        json += ",\"" + key + "\":[";
        for (int r = 0; r < 4; ++r) {
          json += r ? "," : "";
          json += "[";
          for (int c = 0; c < 4; ++c) {
            json += c ? "," : "";
            json += std::to_string(matrix(r, c));
          }
          json += "]";
        }
        json += "]";
      };
    if (transform) {append_matrix("transform", *transform);}
    // Diagnostic only: never broadcast an unaccepted candidate as TF.
    if (preview_transform_) {append_matrix("preview_transform", *preview_transform_);}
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
  int omp_threads_ {2};
  std::string map_path_;
  std::string odom_topic_;
  std::string scan_topic_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string imu_topic_;
  bool gravity_alignment_ {true};
  int gravity_min_samples_ {50};
  int init_confirmations_ {3};

  double voxel_size_ {0.3};
  int max_points_source_ {50000};
  int max_points_target_ {200000};
  double loc_period_ {1.0};
  double stale_timeout_ {3.0};

  double threshold_init_ {0.6};
  double threshold_regular_ {0.8};
  double max_correction_translation_ {0.6};
  double max_correction_angle_deg_ {12.0};
  double max_init_translation_ {3.0};
  double max_init_angle_deg_ {25.0};
  double max_inlier_rmse_ {0.25};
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
  rclcpp::Time scan_stamp_;
  std::optional<Eigen::Vector3d> up_odom_;
  GravityInitializer gravity_initializer_;
  int64_t last_processed_stamp_ns_ {-1};
  std::optional<Eigen::Matrix4d> preview_transform_;
  double last_compute_ms_ {0.0};
  double last_scan_age_ {0.0};
  std::optional<Eigen::Matrix4d> requested_pose_;
  std::optional<Eigen::Matrix4d> pending_pose_;
  uint64_t initial_request_generation_ {0};
  std::optional<Eigen::Matrix4d> last_init_candidate_;
  int init_hits_ {0};
  bool guess_ready_ {false};

  Eigen::Matrix4d T_map_odom_ {Eigen::Matrix4d::Identity()};
  bool initialized_ {false};

  Kalman1D kf_xf_, kf_yf_, kf_zf_;
  bool kf_ready_ {false};

  std::mutex mutex_;
  rclcpp::CallbackGroup::SharedPtr sensor_group_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_sub_;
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
    auto node = std::make_shared<open3d_loc::Open3dLocNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(rclcpp::get_logger("open3d_loc"), "startup failed: %s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
