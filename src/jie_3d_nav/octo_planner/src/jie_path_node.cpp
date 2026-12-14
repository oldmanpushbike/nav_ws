#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <queue>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "jie_map_msgs/srv/export_navigation_snapshot.hpp"
#include "jie_map_msgs/srv/get_navigation_map_meta.hpp"
#include "octomap/OcTree.h"
#include "octomap_msgs/conversions.h"
#include "octomap_msgs/msg/octomap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace
{
struct GridIndex
{
  int x;
  int y;
  int z;

  bool operator==(const GridIndex & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct GridIndexHash
{
  std::size_t operator()(const GridIndex & k) const
  {
    const std::size_t h1 = std::hash<int>{}(k.x);
    const std::size_t h2 = std::hash<int>{}(k.y);
    const std::size_t h3 = std::hash<int>{}(k.z);
    return h1 ^ (h2 << 1) ^ (h3 << 2);
  }
};

// A* 状态 = 位置 + 来向。只带位置时，转向代价在合并同位置不同来向时丢失，
// 导致路径反复左右折返（波形）。把来向纳入状态后，转向代价才真正生效。
struct StateKey
{
  int x;
  int y;
  int z;
  int dx;
  int dy;
  int dz;

  bool operator==(const StateKey & o) const
  {
    return x == o.x && y == o.y && z == o.z && dx == o.dx && dy == o.dy && dz == o.dz;
  }
};

struct StateKeyHash
{
  std::size_t operator()(const StateKey & k) const
  {
    std::size_t h = std::hash<int>{}(k.x);
    h = h * 31 + std::hash<int>{}(k.y);
    h = h * 31 + std::hash<int>{}(k.z);
    h = h * 31 + std::hash<int>{}(k.dx + 1);
    h = h * 31 + std::hash<int>{}(k.dy + 1);
    h = h * 31 + std::hash<int>{}(k.dz + 1);
    return h;
  }
};

struct QueueNode
{
  GridIndex idx;
  double f;
  double g;
};

struct QueueNodeCompare
{
  bool operator()(const QueueNode & a, const QueueNode & b) const
  {
    return a.f > b.f;
  }
};

double euclidean(const GridIndex & a, const GridIndex & b)
{
  const double dx = static_cast<double>(a.x - b.x);
  const double dy = static_cast<double>(a.y - b.y);
  const double dz = static_cast<double>(a.z - b.z);
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

std::uint64_t hashOctomapData(const std::vector<int8_t> & data)
{
  // FNV-1a 64-bit
  std::uint64_t h = 1469598103934665603ULL;
  for (const auto v : data) {
    h ^= static_cast<std::uint8_t>(v);
    h *= 1099511628211ULL;
  }
  return h;
}
}  // namespace

class JiePathNode : public rclcpp::Node
{
public:
  JiePathNode()
  : Node("jie_path_node"),
    map_ready_(false),
    has_start_(false),
    has_goal_(false),
    planning_in_progress_(false),
    plan_seq_(0),
    last_success_seq_(0)
  {
    declare_parameter<std::string>("octomap_topic", "/octomap");
    declare_parameter<std::string>("start_topic", "/start_point");
    declare_parameter<std::string>("goal_topic", "/goal_point");
    declare_parameter<std::string>("goal_pose_topic", "/goal_pose");
    declare_parameter<std::string>("path_topic", "/planned_path");
    declare_parameter<std::string>("path_marker_topic", "/planned_path_marker");
    declare_parameter<std::string>("preblocked_marker_topic", "/preblocked_cells_markers");
    declare_parameter<std::string>("external_preblocked_marker_topic", "/edited_preblocked_cells_markers");
    declare_parameter<std::string>("edited_occupied_marker_topic", "/edited_occupied_markers");
    declare_parameter<std::string>("traversable_marker_topic", "/traversable_cells_markers");
    declare_parameter<std::string>("risk_cost_topic", "/risk_cost_cells");
    declare_parameter<std::string>("frame_id", "map");
    declare_parameter<double>("robot_radius", 0.20);
    declare_parameter<int>("max_iterations", 600000);
    declare_parameter<int>("snap_search_radius_cells", 4);
    declare_parameter<bool>("require_ground_support", true);
    declare_parameter<bool>("strict_direct_ground_support", true);
    declare_parameter<int>("ground_support_xy_radius_cells", 1);
    declare_parameter<int>("ground_support_depth_cells", 2);
    // --- 高度图通行模型 ---
    // Δ≤1格: 正常通行; Δ=2格: 通行但加代价; Δ≥3格: 禁行(整列从站立层铺到顶部)
    declare_parameter<double>("navigation_max_height", 1.5);
    declare_parameter<int>("step_free_cells", 1);
    declare_parameter<int>("step_cost_cells", 2);
    declare_parameter<int>("step_blocked_cells", 3);
    // 代价来源：2 格突变(台坎) + 到最近禁行(墙)的距离衰减代价
    declare_parameter<double>("step_penalty_weight", 2.0);
    declare_parameter<int>("step_penalty_radius", 1);
    declare_parameter<bool>("enable_wall_distance_cost", true);
    declare_parameter<double>("wall_cost_max", 8.0);
    declare_parameter<double>("wall_cost_falloff", 1.8);
    // 转向代价：抑制路线频繁折返，鼓励走直线
    declare_parameter<bool>("enable_turn_penalty", true);
    declare_parameter<double>("turn_penalty_weight", 6.0);
    // 路径简化：若两点间直线全程可通行，则跳过中间点，消除 26 邻域锯齿
    declare_parameter<bool>("enable_path_simplify", true);
    declare_parameter<int>("min_region_cells", 4);
    declare_parameter<bool>("enable_preblocked_costmap", true);
    declare_parameter<int>("preblocked_costmap_radius_cells", 3);
    declare_parameter<double>("preblocked_costmap_weight", 1.5);
    declare_parameter<bool>("lowest_traversable_only", false);
    declare_parameter<std::string>("map_id", "navigation_map");
    declare_parameter<std::string>("source_world_file", "");

    const auto octomap_topic = get_parameter("octomap_topic").as_string();
    const auto start_topic = get_parameter("start_topic").as_string();
    const auto goal_topic = get_parameter("goal_topic").as_string();
    const auto goal_pose_topic = get_parameter("goal_pose_topic").as_string();
    const auto path_topic = get_parameter("path_topic").as_string();
    const auto path_marker_topic = get_parameter("path_marker_topic").as_string();
    const auto preblocked_marker_topic = get_parameter("preblocked_marker_topic").as_string();
    const auto external_preblocked_marker_topic =
      get_parameter("external_preblocked_marker_topic").as_string();
    const auto edited_occupied_marker_topic =
      get_parameter("edited_occupied_marker_topic").as_string();
    const auto traversable_marker_topic = get_parameter("traversable_marker_topic").as_string();
    const auto risk_cost_topic = get_parameter("risk_cost_topic").as_string();

    octomap_sub_ = create_subscription<octomap_msgs::msg::Octomap>(
      octomap_topic, rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&JiePathNode::onOctomap, this, std::placeholders::_1));
    start_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      start_topic, rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&JiePathNode::onStart, this, std::placeholders::_1));
    goal_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      goal_topic, rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&JiePathNode::onGoal, this, std::placeholders::_1));
    goal_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      goal_pose_topic, rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&JiePathNode::onGoalPose, this, std::placeholders::_1));
    workbench_plan_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
      "/workbench/plan_request", rclcpp::QoS(10).reliable(),
      std::bind(&JiePathNode::onWorkbenchPlan, this, std::placeholders::_1));
    external_preblocked_sub_ = create_subscription<visualization_msgs::msg::Marker>(
      external_preblocked_marker_topic, rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&JiePathNode::onExternalPreblockedMarker, this, std::placeholders::_1));
    edited_occupied_sub_ = create_subscription<visualization_msgs::msg::Marker>(
      edited_occupied_marker_topic, rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&JiePathNode::onEditedOccupiedMarker, this, std::placeholders::_1));

    path_pub_ = create_publisher<nav_msgs::msg::Path>(
      path_topic, rclcpp::QoS(1).transient_local().reliable());
    path_marker_pub_ = create_publisher<visualization_msgs::msg::Marker>(
      path_marker_topic, rclcpp::QoS(1).transient_local().reliable());
    octomap_pub_ = create_publisher<octomap_msgs::msg::Octomap>(
      octomap_topic, rclcpp::QoS(1).transient_local().reliable());
    preblocked_marker_pub_ = create_publisher<visualization_msgs::msg::Marker>(
      preblocked_marker_topic, rclcpp::QoS(1).transient_local().reliable());
    traversable_marker_pub_ = create_publisher<visualization_msgs::msg::Marker>(
      traversable_marker_topic, rclcpp::QoS(1).transient_local().reliable());
    risk_cost_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      risk_cost_topic, rclcpp::QoS(1).transient_local().reliable());
    get_meta_srv_ = create_service<jie_map_msgs::srv::GetNavigationMapMeta>(
      "~/get_meta",
      std::bind(
        &JiePathNode::handleGetMapMeta, this, std::placeholders::_1,
        std::placeholders::_2));
    // 运行时可调参数：修改后立即重算通行/禁行/代价层，避免"显示与规划判定不一致"
    param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        bool need_rebuild = false;
        for (const auto & p : params) {
          const auto & name = p.get_name();
          if (name == "robot_radius" || name == "step_free_cells" ||
            name == "step_cost_cells" || name == "step_blocked_cells" ||
            name == "navigation_max_height" || name == "min_region_cells" ||
            name == "step_penalty_weight" || name == "step_penalty_radius" ||
            name == "wall_cost_max" || name == "wall_cost_falloff" ||
            name == "enable_wall_distance_cost" || name == "preblocked_costmap_weight")
          {
            need_rebuild = true;
          }
        }
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        if (need_rebuild && octree_ && map_ready_) {
          pending_rebuild_ = true;
        }
        return result;
      });

    // 定期重发三层 Marker。上游用 TRANSIENT_LOCAL 保证晚订阅者能收到，但
    // 网页端 roslib 版本较老，不支持 QoS 参数，只能以 VOLATILE 订阅，导致
    // 不匹配收不到消息。这里额外以低频重发兜底，两种订阅方式都能拿到数据。
    layer_republish_timer_ = create_wall_timer(
      std::chrono::milliseconds(2000),
      [this]() {
        if (!octree_) {
          return;
        }
        publishPreblockedCellsMarker();
        publishCellSetMarker(
          traversable_cells_, traversable_marker_pub_, "traversable_cells",
          0.20F, 0.95F, 0.55F, 0.55F);
        publishRiskCostCloud();
      });

    rebuild_timer_ = create_wall_timer(
      std::chrono::milliseconds(200),
      [this]() {
        if (!pending_rebuild_ || !octree_ || !map_ready_) {
          return;
        }
        pending_rebuild_ = false;
        rebuildPreblockedCells();
        rebuildDerivedLayers();
        rebuildPreblockedCostmap();
        RCLCPP_INFO(
          get_logger(), "Layers rebuilt after parameter change (robot_radius=%.2f)",
          get_parameter("robot_radius").as_double());
        if (has_start_ && has_goal_) {
          planAndPublish();
        }
      });
    export_snapshot_srv_ = create_service<jie_map_msgs::srv::ExportNavigationSnapshot>(
      "~/export_snapshot",
      std::bind(
        &JiePathNode::handleExportSnapshot, this, std::placeholders::_1,
        std::placeholders::_2));

    RCLCPP_INFO(
      get_logger(),
      "jie_path_node started. octomap=%s start=%s goal=%s path=%s preblocked_marker=%s "
      "edited_occupied=%s meta_service=%s export_service=%s",
      octomap_topic.c_str(), start_topic.c_str(), goal_topic.c_str(), path_topic.c_str(),
      preblocked_marker_topic.c_str(), edited_occupied_marker_topic.c_str(), "~/get_meta",
      "~/export_snapshot");
  }

private:
  void fillBounds(
    geometry_msgs::msg::Point & min_bound,
    geometry_msgs::msg::Point & max_bound) const
  {
    if (!octree_) {
      return;
    }
    double min_x, min_y, min_z, max_x, max_y, max_z;
    octree_->getMetricMin(min_x, min_y, min_z);
    octree_->getMetricMax(max_x, max_y, max_z);
    min_bound.x = min_x;
    min_bound.y = min_y;
    min_bound.z = min_z;
    max_bound.x = max_x;
    max_bound.y = max_y;
    max_bound.z = max_z;
  }

  void handleGetMapMeta(
    const std::shared_ptr<jie_map_msgs::srv::GetNavigationMapMeta::Request> /*request*/,
    std::shared_ptr<jie_map_msgs::srv::GetNavigationMapMeta::Response> response)
  {
    response->success = map_ready_ && static_cast<bool>(octree_);
    response->message = response->success ? "ok" : "octomap not ready";
    response->map_id = get_parameter("map_id").as_string();
    response->frame_id = get_parameter("frame_id").as_string();
    response->resolution = octree_ ? octree_->getResolution() : 0.0;
    fillBounds(response->min_bound, response->max_bound);
    response->robot_radius = get_parameter("robot_radius").as_double();
    response->snap_search_radius_cells = get_parameter("snap_search_radius_cells").as_int();
    response->require_ground_support = get_parameter("require_ground_support").as_bool();
    response->strict_direct_ground_support =
      get_parameter("strict_direct_ground_support").as_bool();
    response->ground_support_xy_radius_cells =
      get_parameter("ground_support_xy_radius_cells").as_int();
    response->ground_support_depth_cells = get_parameter("ground_support_depth_cells").as_int();
    response->enable_preblocked_costmap = get_parameter("enable_preblocked_costmap").as_bool();
    response->preblocked_costmap_radius_cells =
      get_parameter("preblocked_costmap_radius_cells").as_int();
    response->preblocked_costmap_weight = get_parameter("preblocked_costmap_weight").as_double();
    response->source_world_file = get_parameter("source_world_file").as_string();
  }

  void handleExportSnapshot(
    const std::shared_ptr<jie_map_msgs::srv::ExportNavigationSnapshot::Request> request,
    std::shared_ptr<jie_map_msgs::srv::ExportNavigationSnapshot::Response> response)
  {
    if (!map_ready_ || !octree_) {
      response->success = false;
      response->message = "octomap not ready";
      response->snapshot_stamp = now();
      return;
    }

    if (request->recompute_layers) {
      rebuildPreblockedCells();
      rebuildDerivedLayers();
      rebuildPreblockedCostmap();
    } else {
      publishPreblockedCellsMarker();
      publishCellSetMarker(
        traversable_cells_, traversable_marker_pub_, "traversable_cells", 0.20F, 0.95F, 0.55F,
        0.55F);
      publishRiskCostCloud();
    }

    response->success = true;
    response->message = "snapshot ready";
    response->snapshot_stamp = now();
  }

  void onOctomap(const octomap_msgs::msg::Octomap::SharedPtr msg)
  {
    const std::uint64_t map_hash = hashOctomapData(msg->data);
    if (map_ready_ && map_hash == last_octomap_hash_) {
      return;
    }

    octree_.reset(dynamic_cast<octomap::OcTree *>(octomap_msgs::msgToMap(*msg)));
    if (!octree_) {
      RCLCPP_ERROR(get_logger(), "Failed to convert OctoMap message to OcTree.");
      return;
    }
    map_ready_ = true;
    last_octomap_hash_ = map_hash;
    clearNavigationStateAndPublish(msg->header.frame_id);
    rebuildPreblockedCells();
    rebuildDerivedLayers();
    rebuildPreblockedCostmap();
  }

  void onEditedOccupiedMarker(const visualization_msgs::msg::Marker::SharedPtr msg)
  {
    if (msg->type != visualization_msgs::msg::Marker::CUBE_LIST) {
      RCLCPP_WARN(get_logger(), "Ignored edited occupied marker because it is not CUBE_LIST.");
      return;
    }

    const double resolution = markerResolution(*msg);
    if (resolution <= 0.0) {
      RCLCPP_WARN(get_logger(), "Ignored edited occupied marker because scale is invalid.");
      return;
    }

    auto edited_tree = std::make_shared<octomap::OcTree>(resolution);
    for (const auto & point : msg->points) {
      edited_tree->updateNode(
        octomap::point3d(
          static_cast<float>(point.x), static_cast<float>(point.y), static_cast<float>(point.z)),
        true);
    }
    edited_tree->updateInnerOccupancy();

    octree_ = edited_tree;
    map_ready_ = true;
    last_octomap_hash_ = 0;
    if (!msg->header.frame_id.empty()) {
      set_parameter(rclcpp::Parameter("frame_id", msg->header.frame_id));
    }

    publishCurrentOctomap();
    rebuildPreblockedCells();
    rebuildDerivedLayers();
    rebuildPreblockedCostmap();

    RCLCPP_INFO(
      get_logger(),
      "Edited occupied marker applied. occupied_cells=%zu resolution=%.3f",
      msg->points.size(), resolution);

    if (has_start_ && has_goal_) {
      const bool ok = planAndPublish();
      if (!ok) {
        RCLCPP_WARN(get_logger(), "No path found after edited occupied map refresh.");
      }
    }
  }

  static double markerResolution(const visualization_msgs::msg::Marker & msg)
  {
    const double sx = msg.scale.x > 0.0 ? msg.scale.x : 0.0;
    const double sy = msg.scale.y > 0.0 ? msg.scale.y : 0.0;
    const double sz = msg.scale.z > 0.0 ? msg.scale.z : 0.0;
    if (sx <= 0.0 && sy <= 0.0 && sz <= 0.0) {
      return 0.0;
    }
    if (sx > 0.0) {
      return sx;
    }
    if (sy > 0.0) {
      return sy;
    }
    return sz;
  }

  void publishCurrentOctomap()
  {
    if (!octree_ || !octomap_pub_) {
      return;
    }

    octomap_msgs::msg::Octomap msg;
    msg.header.stamp = now();
    msg.header.frame_id = get_parameter("frame_id").as_string();
    if (!octomap_msgs::fullMapToMsg(*octree_, msg)) {
      RCLCPP_WARN(get_logger(), "Failed to publish edited OctoMap message.");
      return;
    }
    octomap_pub_->publish(msg);
  }

  void onWorkbenchPlan(const geometry_msgs::msg::PoseArray::SharedPtr msg)
  {
    // One DDS sample per goal: callbacks on separate topics have no global ordering.
    // Keep the legacy start/goal topics for other clients.
    if (msg->poses.size() != 2 || msg->header.frame_id != get_parameter("frame_id").as_string()) {
      RCLCPP_WARN(get_logger(), "Expected a workbench request with start and goal in the map frame");
      return;
    }
    start_point_.header = goal_point_.header = goal_pose_.header = msg->header;
    start_point_.point = msg->poses[0].position;
    goal_point_.point = msg->poses[1].position;
    goal_pose_.pose = msg->poses[1];
    has_start_ = has_goal_ = has_goal_pose_ = true;
    RCLCPP_INFO(get_logger(), "Workbench plan: [%.3f, %.3f, %.3f] -> [%.3f, %.3f, %.3f]",
      start_point_.point.x, start_point_.point.y, start_point_.point.z,
      goal_point_.point.x, goal_point_.point.y, goal_point_.point.z);
    tryPlan(true);
  }

  void onStart(const geometry_msgs::msg::PointStamped::SharedPtr msg)
  {
    start_point_ = *msg;
    has_start_ = true;
    // 规划进行中收到新起点：标记脏，等本轮结束后用最新起点+目标重算，
    // 避免"用旧起点配新目标"产出过期路径。
    if (planning_in_progress_) {
      replan_pending_ = true;
    }
    RCLCPP_INFO(
      get_logger(), "Start set to [%.3f, %.3f, %.3f]",
      msg->point.x, msg->point.y, msg->point.z);
  }

  void onGoal(const geometry_msgs::msg::PointStamped::SharedPtr msg)
  {
    goal_point_ = *msg;
    has_goal_ = true;
    if (planning_in_progress_) {
      replan_pending_ = true;
    }
    RCLCPP_INFO(
      get_logger(), "Goal set to [%.3f, %.3f, %.3f]",
      msg->point.x, msg->point.y, msg->point.z);
    tryPlan();
  }

  void onGoalPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    goal_pose_ = *msg;
    has_goal_pose_ = true;
    const double yaw = std::atan2(
      2.0 * (msg->pose.orientation.w * msg->pose.orientation.z +
      msg->pose.orientation.x * msg->pose.orientation.y),
      1.0 - 2.0 * (
        msg->pose.orientation.y * msg->pose.orientation.y +
        msg->pose.orientation.z * msg->pose.orientation.z));
    RCLCPP_INFO(
      get_logger(), "Goal pose yaw set to %.1f deg in frame %s",
      yaw * 180.0 / M_PI,
      msg->header.frame_id.empty() ? get_parameter("frame_id").as_string().c_str() :
      msg->header.frame_id.c_str());

    // GUI publishes goal_point and goal_pose back-to-back. Replan here so the
    // newest terminal orientation is reflected in /planned_path.
    tryPlan();
  }

  void tryPlan(bool report_empty = false)
  {
    if (!map_ready_ || !has_start_ || !has_goal_ || planning_in_progress_) {
      return;
    }
    planning_in_progress_ = true;
    replan_pending_ = false;
    ++plan_seq_;
    const bool ok = planAndPublish();
    planning_in_progress_ = false;
    if (replan_pending_) {
      // 规划期间起点或目标已更新，立即用最新数据重算一次
      replan_pending_ = false;
      tryPlan(report_empty);
      return;
    }
    if (!ok) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "A* planning failed.");
      if (report_empty) {
        clearNavigationStateAndPublish(goal_point_.header.frame_id);
      }
    } else {
      last_success_seq_ = plan_seq_;
    }
  }

  void clearNavigationStateAndPublish(const std::string & frame_id)
  {
    has_start_ = false;
    has_goal_ = false;
    has_goal_pose_ = false;
    planning_in_progress_ = false;
    ++plan_seq_;

    const auto stamp = now();
    const std::string resolved_frame =
      frame_id.empty() ? get_parameter("frame_id").as_string() : frame_id;

    nav_msgs::msg::Path empty_path;
    empty_path.header.stamp = stamp;
    empty_path.header.frame_id = resolved_frame;
    path_pub_->publish(empty_path);

    visualization_msgs::msg::Marker delete_path;
    delete_path.header = empty_path.header;
    delete_path.ns = "jie_path";
    delete_path.id = 0;
    delete_path.action = visualization_msgs::msg::Marker::DELETE;
    path_marker_pub_->publish(delete_path);

    RCLCPP_INFO(get_logger(), "Cleared start, goal, and previous path after OctoMap update.");
  }

  GridIndex worldToGrid(double x, double y, double z) const
  {
    const double r = octree_->getResolution();
    return GridIndex{
      static_cast<int>(std::floor(x / r)),
      static_cast<int>(std::floor(y / r)),
      static_cast<int>(std::floor(z / r))};
  }

  octomap::point3d gridToWorld(const GridIndex & idx) const
  {
    const double r = octree_->getResolution();
    return octomap::point3d(
      static_cast<float>((static_cast<double>(idx.x) + 0.5) * r),
      static_cast<float>((static_cast<double>(idx.y) + 0.5) * r),
      static_cast<float>((static_cast<double>(idx.z) + 0.5) * r));
  }

  bool isInsideMetricBounds(const GridIndex & idx) const
  {
    double min_x, min_y, min_z, max_x, max_y, max_z;
    octree_->getMetricMin(min_x, min_y, min_z);
    octree_->getMetricMax(max_x, max_y, max_z);
    const auto p = gridToWorld(idx);
    return p.x() >= static_cast<float>(min_x) && p.x() <= static_cast<float>(max_x) &&
           p.y() >= static_cast<float>(min_y) && p.y() <= static_cast<float>(max_y) &&
           p.z() >= static_cast<float>(min_z) && p.z() <= static_cast<float>(max_z);
  }

  bool hasGroundSupport(
    const GridIndex & idx, bool strict_direct_ground_support, int support_xy_radius_cells,
    int support_depth_cells) const
  {
    if (strict_direct_ground_support) {
      GridIndex below{idx.x, idx.y, idx.z - 1};
      if (!isInsideMetricBounds(below)) {
        return false;
      }
      const auto p = gridToWorld(below);
      const octomap::OcTreeNode * node = octree_->search(p);
      return node && octree_->isNodeOccupied(node);
    }

    for (int dz = 1; dz <= std::max(1, support_depth_cells); ++dz) {
      for (int dx = -support_xy_radius_cells; dx <= support_xy_radius_cells; ++dx) {
        for (int dy = -support_xy_radius_cells; dy <= support_xy_radius_cells; ++dy) {
          GridIndex below{idx.x + dx, idx.y + dy, idx.z - dz};
          if (!isInsideMetricBounds(below)) {
            continue;
          }
          const auto p = gridToWorld(below);
          const octomap::OcTreeNode * node = octree_->search(p);
          if (node && octree_->isNodeOccupied(node)) {
            return true;
          }
        }
      }
    }
    return false;
  }

  bool isOccupiedCell(const GridIndex & idx) const
  {
    if (!isInsideMetricBounds(idx)) {
      return false;
    }
    const auto p = gridToWorld(idx);
    const octomap::OcTreeNode * node = octree_->search(p);
    return node && octree_->isNodeOccupied(node);
  }

  bool hasNonOccupiedNeighborSameLevel(const GridIndex & idx) const
  {
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const GridIndex n{idx.x + dx, idx.y + dy, idx.z};
        if (!isInsideMetricBounds(n)) {
          continue;
        }
        if (!isOccupiedCell(n)) {
          return true;
        }
      }
    }
    return false;
  }

  bool hasSameLevelNeighborWithOccupiedBelow(const GridIndex & idx) const
  {
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const GridIndex n{idx.x + dx, idx.y + dy, idx.z};
        if (!isInsideMetricBounds(n)) {
          continue;
        }
        const GridIndex n_below{n.x, n.y, n.z - 1};
        if (!isInsideMetricBounds(n_below)) {
          continue;
        }
        if (isOccupiedCell(n_below)) {
          return true;
        }
      }
    }
    return false;
  }

  bool hasSameLevelNeighborWithOccupiedAbove(const GridIndex & idx) const
  {
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const GridIndex n{idx.x + dx, idx.y + dy, idx.z};
        if (!isInsideMetricBounds(n)) {
          continue;
        }
        const GridIndex n_above1{n.x, n.y, n.z + 1};
        if (!isInsideMetricBounds(n_above1)) {
          continue;
        }
        if (isOccupiedCell(n_above1)) {
          return true;
        }
      }
    }
    return false;
  }

  double getPreblockedCost(const GridIndex & idx) const
  {
    const auto it = preblocked_costmap_.find(idx);
    if (it == preblocked_costmap_.end()) {
      return 0.0;
    }
    return it->second;
  }

  void publishCellSetMarker(
    const std::unordered_set<GridIndex, GridIndexHash> & cells,
    const rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr & publisher,
    const std::string & ns, float r_color, float g_color, float b_color, float a_color) const
  {
    if (!octree_ || !publisher) {
      return;
    }
    visualization_msgs::msg::Marker marker;
    marker.header.stamp = now();
    marker.header.frame_id = get_parameter("frame_id").as_string();
    marker.ns = ns;
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    const double resolution = octree_->getResolution();
    marker.scale.x = resolution;
    marker.scale.y = resolution;
    marker.scale.z = resolution;
    marker.color.r = r_color;
    marker.color.g = g_color;
    marker.color.b = b_color;
    marker.color.a = a_color;
    marker.points.reserve(cells.size());
    for (const auto & c : cells) {
      const auto p = gridToWorld(c);
      geometry_msgs::msg::Point q;
      q.x = p.x();
      q.y = p.y();
      q.z = p.z();
      marker.points.push_back(q);
    }
    publisher->publish(marker);
  }

  // ===================== 高度图通行模型 =====================
  // 每个 XY 列只取"最低的 下方有占据、上方为空 的空隙层"作为站立层。
  // 与 4 邻域已知列的最大高度差决定该列属于 自由通行 / 加代价 / 禁行。
  // 空白列(无占据)不输出任何层。
  void rebuildHeightMap()
  {
    height_map_.clear();
    if (!octree_) {
      return;
    }
    const double r = octree_->getResolution();
    const double nav_top = get_parameter("navigation_max_height").as_double();
    std::unordered_map<int64_t, std::set<int>> columns;
    for (auto it = octree_->begin_leafs(); it != octree_->end_leafs(); ++it) {
      if (!octree_->isNodeOccupied(*it)) {
        continue;
      }
      const int gx = static_cast<int>(std::floor(it.getX() / r));
      const int gy = static_cast<int>(std::floor(it.getY() / r));
      const int gz = static_cast<int>(std::floor(it.getZ() / r));
      const int64_t key = (static_cast<int64_t>(gx) << 32) ^
        static_cast<int64_t>(static_cast<uint32_t>(gy));
      columns[key].insert(gz);
    }
    const int top_idx = static_cast<int>(std::ceil(nav_top / r));
    for (const auto & entry : columns) {
      const auto & zs = entry.second;
      const int z_low = *zs.begin();
      int z_stand = z_low + 1;
      while (zs.count(z_stand)) {
        ++z_stand;   // 连续占据的上方第一个空格
      }
      if (z_stand > top_idx) {
        continue;    // 已超出导航高度上限，不参与
      }
      height_map_[entry.first] = z_stand;
    }
    RCLCPP_INFO(
      get_logger(), "Height map: columns=%zu top_index=%d", height_map_.size(), top_idx);
  }

  int heightAt(int64_t key) const
  {
    const auto found = height_map_.find(key);
    return found == height_map_.end() ? std::numeric_limits<int>::min() : found->second;
  }

  static int64_t colKey(int gx, int gy)
  {
    return (static_cast<int64_t>(gx) << 32) ^ static_cast<int64_t>(static_cast<uint32_t>(gy));
  }

  // 4 邻域中已知列的最大高度差；无已知邻居返回 -1
  int maxNeighbourRise(int gx, int gy, int z_stand) const
  {
    int rise = -1;
    const int dx[4] = {1, -1, 0, 0};
    const int dy[4] = {0, 0, 1, -1};
    for (int i = 0; i < 4; ++i) {
      const int nz = heightAt(colKey(gx + dx[i], gy + dy[i]));
      if (nz == std::numeric_limits<int>::min()) {
        continue;
      }
      rise = std::max(rise, std::abs(z_stand - nz));
    }
    return rise;
  }

  void rebuildPreblockedCells()
  {
    preblocked_cells_.clear();
    if (!octree_) {
      return;
    }
    rebuildHeightMap();
    const int blocked_cells = std::max(1, static_cast<int>(
      get_parameter("step_blocked_cells").as_int()));
    const int top_idx = static_cast<int>(std::ceil(
      get_parameter("navigation_max_height").as_double() / octree_->getResolution()));
    for (const auto & entry : height_map_) {
      const int gx = static_cast<int>(static_cast<uint32_t>(entry.first >> 32));
      const int gy = static_cast<int>(static_cast<uint32_t>(entry.first & 0xffffffff));
      const int z_stand = entry.second;
      const int rise = maxNeighbourRise(gx, gy, z_stand);
      if (rise < 0 || rise < blocked_cells) {
        continue;
      }
      // 禁行：从站立层一路铺到导航上限，形成竖直墙面
      for (int z = z_stand; z <= top_idx; ++z) {
        const GridIndex idx{gx, gy, z};
        if (!isInsideMetricBounds(idx) || isOccupiedCell(idx)) {
          continue;
        }
        preblocked_cells_.insert(idx);
      }
    }
    for (const auto & c : external_preblocked_cells_) {
      if (isInsideMetricBounds(c) && !isOccupiedCell(c)) {
        preblocked_cells_.insert(c);
      }
    }
    RCLCPP_INFO(
      get_logger(),
      "Preprocess mask rebuilt (height-map). preblocked_cells=%zu external=%zu blocked_at_rise=%d",
      preblocked_cells_.size(), external_preblocked_cells_.size(), blocked_cells);
    publishPreblockedCellsMarker();
  }

  void onExternalPreblockedMarker(const visualization_msgs::msg::Marker::SharedPtr msg)
  {
    external_preblocked_cells_.clear();
    if (!octree_) {
      return;
    }

    for (const auto & point : msg->points) {
      const GridIndex idx = worldToGrid(point.x, point.y, point.z);
      if (isInsideMetricBounds(idx) && !isOccupiedCell(idx)) {
        external_preblocked_cells_.insert(idx);
      }
    }

    RCLCPP_INFO(
      get_logger(),
      "Received external preblocked marker. cells=%zu",
      external_preblocked_cells_.size());

    rebuildPreblockedCells();
    rebuildDerivedLayers();
    rebuildPreblockedCostmap();

    if (map_ready_ && has_start_ && has_goal_) {
      const bool ok = planAndPublish();
      if (!ok) {
        RCLCPP_WARN(get_logger(), "No path found after external preblocked update.");
      }
    }
  }

  void rebuildPreblockedCostmap()
  {
    preblocked_costmap_.clear();
    if (!octree_ || height_map_.empty()) {
      return;
    }
    if (!get_parameter("enable_preblocked_costmap").as_bool()) {
      return;
    }
    const int cost_rise = std::max(1, static_cast<int>(
      get_parameter("step_cost_cells").as_int()));       // 2 格突变
    const int blocked_rise = std::max(1, static_cast<int>(
      get_parameter("step_blocked_cells").as_int()));    // 3 格以上(禁行)
    const double step_weight = get_parameter("step_penalty_weight").as_double();
    const int step_radius = std::max(0, static_cast<int>(
      get_parameter("step_penalty_radius").as_int()));

    // ---- ① 到最近禁行(墙)的距离场，代价随距离衰减 ----
    // 对所有列做一次 8 邻域 BFS，得到每列到最近禁行列的格数。
    // 这样代价是连续梯度，A* 会自然沿走廊中线行进，而不是贴着墙走。
    if (get_parameter("enable_wall_distance_cost").as_bool()) {
      const double wall_cost_max = get_parameter("wall_cost_max").as_double();
      const double falloff = std::max(0.5, get_parameter("wall_cost_falloff").as_double());
      std::unordered_set<int64_t> blocked_columns;
      for (const auto & entry : height_map_) {
        const int gx = static_cast<int>(static_cast<uint32_t>(entry.first >> 32));
        const int gy = static_cast<int>(static_cast<uint32_t>(entry.first & 0xffffffff));
        if (maxNeighbourRise(gx, gy, entry.second) >= blocked_rise) {
          blocked_columns.insert(entry.first);
        }
      }
      std::unordered_map<int64_t, int> distance;
      std::queue<std::pair<int, int>> candidates;
      for (const auto key : blocked_columns) {
        const int gx = static_cast<int>(static_cast<uint32_t>(key >> 32));
        const int gy = static_cast<int>(static_cast<uint32_t>(key & 0xffffffff));
        distance.emplace(key, 0);
        candidates.emplace(gx, gy);
      }
      const int max_dist = static_cast<int>(std::ceil(falloff)) + 1;
      const int ddx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
      const int ddy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
      while (!candidates.empty()) {
        const auto cur = candidates.front();
        candidates.pop();
        const int64_t cur_key = colKey(cur.first, cur.second);
        const int d = distance[cur_key];
        if (d >= max_dist) {
          continue;
        }
        for (int i = 0; i < 8; ++i) {
          const int nx = cur.first + ddx[i];
          const int ny = cur.second + ddy[i];
          const int64_t nkey = colKey(nx, ny);
          if (distance.count(nkey)) {
            continue;
          }
          if (!height_map_.count(nkey)) {
            continue;   // 空白列不参与距离场
          }
          distance.emplace(nkey, d + 1);
          candidates.emplace(nx, ny);
        }
      }
      std::size_t wall_cells = 0;
      for (const auto & entry : height_map_) {
        const auto found = distance.find(entry.first);
        if (found == distance.end() || found->second == 0) {
          continue;   // 禁行本身或距离场范围外
        }
        const int gx = static_cast<int>(static_cast<uint32_t>(entry.first >> 32));
        const int gy = static_cast<int>(static_cast<uint32_t>(entry.first & 0xffffffff));
        const int z_stand = entry.second;
        const int rise = maxNeighbourRise(gx, gy, z_stand);
        if (rise < 0 || rise >= blocked_rise) {
          continue;
        }
        const double d_metres = found->second * octree_->getResolution();
        const double factor = 1.0 - (d_metres / falloff);
        if (factor <= 0.0) {
          continue;
        }
        const float cost = static_cast<float>(wall_cost_max * factor);
        const GridIndex idx{gx, gy, z_stand};
        if (!isInsideMetricBounds(idx) || isOccupiedCell(idx)) {
          continue;
        }
        preblocked_costmap_[idx] = cost;
        ++wall_cells;
      }
      RCLCPP_INFO(
        get_logger(), "Wall distance cost: cells=%zu max=%.2f falloff=%.2f",
        wall_cells, wall_cost_max, falloff);
    }

    // ---- ② 台坎(Δ=2)周边加代价，与距离场代价取较大值 ----
    std::size_t step_sources = 0;
    for (const auto & entry : height_map_) {
      const int gx = static_cast<int>(static_cast<uint32_t>(entry.first >> 32));
      const int gy = static_cast<int>(static_cast<uint32_t>(entry.first & 0xffffffff));
      const int z_stand = entry.second;
      const int rise = maxNeighbourRise(gx, gy, z_stand);
      if (rise < cost_rise || rise >= blocked_rise) {
        continue;
      }
      ++step_sources;
      for (int dx = -step_radius; dx <= step_radius; ++dx) {
        for (int dy = -step_radius; dy <= step_radius; ++dy) {
          const int nx = gx + dx;
          const int ny = gy + dy;
          const int nz = heightAt(colKey(nx, ny));
          if (nz == std::numeric_limits<int>::min()) {
            continue;
          }
          const int n_rise = maxNeighbourRise(nx, ny, nz);
          if (n_rise < 0 || n_rise >= blocked_rise) {
            continue;
          }
          const GridIndex idx{nx, ny, nz};
          if (!isInsideMetricBounds(idx) || isOccupiedCell(idx)) {
            continue;
          }
          const float weight = static_cast<float>(step_weight);
          auto found = preblocked_costmap_.find(idx);
          if (found == preblocked_costmap_.end()) {
            preblocked_costmap_.emplace(idx, weight);
          } else if (found->second < weight) {
            found->second = weight;
          }
        }
      }
    }

    RCLCPP_INFO(
      get_logger(), "Cost layer rebuilt: step_sources=%zu step_w=%.2f total_cells=%zu",
      step_sources, step_weight, preblocked_costmap_.size());
    publishRiskCostCloud();
  }

  void publishPreblockedCellsMarker()
  {
    publishCellSetMarker(
      preblocked_cells_, preblocked_marker_pub_, "preblocked_cells", 1.0F, 0.10F, 0.10F, 0.95F);
  }

  void publishRiskCostCloud() const
  {
    if (!risk_cost_pub_) {
      return;
    }

    sensor_msgs::msg::PointCloud2 cloud_msg;
    cloud_msg.header.stamp = now();
    cloud_msg.header.frame_id = get_parameter("frame_id").as_string();

    sensor_msgs::PointCloud2Modifier modifier(cloud_msg);
    modifier.setPointCloud2Fields(
      4,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(preblocked_costmap_.size());

    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud_msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud_msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud_msg, "z");
    sensor_msgs::PointCloud2Iterator<float> iter_i(cloud_msg, "intensity");

    for (const auto & entry : preblocked_costmap_) {
      const auto p = gridToWorld(entry.first);
      *iter_x = p.x();
      *iter_y = p.y();
      *iter_z = p.z();
      *iter_i = static_cast<float>(entry.second);
      ++iter_x;
      ++iter_y;
      ++iter_z;
      ++iter_i;
    }

    risk_cost_pub_->publish(cloud_msg);
  }

  void rebuildDerivedLayers()
  {
    traversable_cells_.clear();
    if (!octree_ || height_map_.empty()) {
      return;
    }
    const int free_cells = std::max(1, static_cast<int>(
      get_parameter("step_free_cells").as_int()));
    const int blocked_cells = std::max(1, static_cast<int>(
      get_parameter("step_blocked_cells").as_int()));
    const int min_region = std::max(1, static_cast<int>(
      get_parameter("min_region_cells").as_int()));

    std::unordered_set<GridIndex, GridIndexHash> candidates;
    for (const auto & entry : height_map_) {
      const int gx = static_cast<int>(static_cast<uint32_t>(entry.first >> 32));
      const int gy = static_cast<int>(static_cast<uint32_t>(entry.first & 0xffffffff));
      const int z_stand = entry.second;
      const int rise = maxNeighbourRise(gx, gy, z_stand);
      if (rise < 0 || rise >= blocked_cells) {
        continue;   // 无邻居 / 已禁行
      }
      const GridIndex idx{gx, gy, z_stand};
      if (!isInsideMetricBounds(idx) || isOccupiedCell(idx)) {
        continue;
      }
      candidates.insert(idx);
    }
    (void)free_cells;

    // 小碎块剔除
    std::unordered_set<GridIndex, GridIndexHash> kept;
    std::unordered_set<GridIndex, GridIndexHash> visited;
    std::vector<GridIndex> stack;
    for (const auto & seed : candidates) {
      if (visited.count(seed)) {
        continue;
      }
      std::vector<GridIndex> region;
      stack.clear();
      stack.push_back(seed);
      visited.insert(seed);
      while (!stack.empty()) {
        const GridIndex cur = stack.back();
        stack.pop_back();
        region.push_back(cur);
        const GridIndex nb[4] = {
          {cur.x + 1, cur.y, cur.z}, {cur.x - 1, cur.y, cur.z},
          {cur.x, cur.y + 1, cur.z}, {cur.x, cur.y - 1, cur.z}};
        for (const auto & n : nb) {
          if (candidates.count(n) && !visited.count(n)) {
            visited.insert(n);
            stack.push_back(n);
          }
        }
      }
      if (static_cast<int>(region.size()) >= min_region) {
        kept.insert(region.begin(), region.end());
      }
    }
    traversable_cells_ = std::move(kept);

    RCLCPP_INFO(
      get_logger(),
      "Traversable rebuilt (height-map): candidates=%zu kept=%zu min_region=%d",
      candidates.size(), traversable_cells_.size(), min_region);
    publishCellSetMarker(
      traversable_cells_, traversable_marker_pub_, "traversable_cells", 0.20F, 0.95F, 0.55F,
      0.55F);
  }

  bool isCellTraversable(
    const GridIndex & idx, double robot_radius, bool require_ground_support,
    bool strict_direct_ground_support,
    int support_xy_radius_cells, int support_depth_cells) const
  {
    if (!isInsideMetricBounds(idx)) {
      return false;
    }

    // 高度图模型：只有"站立层"及其合法延伸才算可通行。
    // 与 rebuildDerivedLayers 使用同一判据，避免规划走进生成时判为不可通的格子。
    if (!height_map_.empty()) {
      const int z_stand = heightAt(colKey(idx.x, idx.y));
      if (z_stand == std::numeric_limits<int>::min()) {
        return false;          // 空白列
      }
      const int rise = maxNeighbourRise(idx.x, idx.y, z_stand);
      const int blocked_cells = std::max(1, static_cast<int>(
        get_parameter("step_blocked_cells").as_int()));
      if (rise < 0 || rise >= blocked_cells) {
        return false;          // 无已知邻居或高度突变
      }
      // 严格只允许该列自己的站立层。原先用 robot_radius 容差，会让 A* 走到
      // 相邻列的非站立层，视觉上就是"路径跑到绿色格子外面/空白区"。
      if (idx.z != z_stand) {
        return false;
      }
      if (isOccupiedCell(idx)) {
        return false;
      }
      if (preblocked_cells_.count(idx)) {
        return false;
      }
      // 车体半径碰撞检查：同高及上方、半径圆内的任何占据或禁行都拒绝。
      // 这一分支之前漏掉了半径检查，导致路径可以贴着墙走（直线简化后更危险）。
      const double r = octree_->getResolution();
      const int n = std::max(1, static_cast<int>(std::ceil(robot_radius / r)));
      const double radius_sq = robot_radius * robot_radius;
      for (int dx = -n; dx <= n; ++dx) {
        for (int dy = -n; dy <= n; ++dy) {
          const double d2 = static_cast<double>(dx * dx + dy * dy) * r * r;
          if (d2 > radius_sq || (dx == 0 && dy == 0)) {
            continue;
          }
          const GridIndex near{idx.x + dx, idx.y + dy, idx.z};
          if (isOccupiedCell(near) || preblocked_cells_.count(near)) {
            return false;
          }
        }
      }
      return true;
    }

    if (require_ground_support &&
      !hasGroundSupport(
        idx, strict_direct_ground_support, support_xy_radius_cells, support_depth_cells))
    {
      return false;
    }

    for (int z = idx.z - 1; z >= 0; --z) {
      const GridIndex below_idx{idx.x, idx.y, z};
      if (isOccupiedCell(below_idx)) {
        break;
      }
      if (preblocked_cells_.find(below_idx) != preblocked_cells_.end()) {
        return false;
      }
    }

    const octomap::point3d center = gridToWorld(idx);
    const double r = octree_->getResolution();
    const int n = std::max(1, static_cast<int>(std::ceil(robot_radius / r)));
    const double radius_sq = robot_radius * robot_radius;

    // Collision check for vehicle body volume (same height and above),
    // while allowing occupied support cells below. Apply the same footprint
    // rule to preblocked cells so a cell is rejected if the vehicle radius
    // overlaps any preblocked voxel.
    for (int dx = -n; dx <= n; ++dx) {
      for (int dy = -n; dy <= n; ++dy) {
        for (int dz = 0; dz <= n; ++dz) {
          const double dist_x = static_cast<double>(dx) * r;
          const double dist_y = static_cast<double>(dy) * r;
          const double dist_z = static_cast<double>(dz) * r;
          const double dist_sq = dist_x * dist_x + dist_y * dist_y + dist_z * dist_z;
          if (dist_sq > radius_sq) {
            continue;
          }
          const octomap::point3d p(
            center.x() + static_cast<float>(dx * r),
            center.y() + static_cast<float>(dy * r),
            center.z() + static_cast<float>(dz * r));
          const GridIndex nearby_idx = worldToGrid(p.x(), p.y(), p.z());
          if (preblocked_cells_.find(nearby_idx) != preblocked_cells_.end()) {
            return false;
          }
          const octomap::OcTreeNode * node = octree_->search(p);
          if (node && octree_->isNodeOccupied(node)) {
            return false;
          }
        }
      }
    }
    return true;
  }

  bool findNearestFreeCell(
    const GridIndex & seed, double robot_radius, int radius_cells, bool require_ground_support,
    bool strict_direct_ground_support, int support_xy_radius_cells, int support_depth_cells,
    GridIndex & out) const
  {
    if (isCellTraversable(
        seed, robot_radius, require_ground_support, strict_direct_ground_support,
        support_xy_radius_cells, support_depth_cells))
    {
      out = seed;
      return true;
    }

    for (int r = 1; r <= radius_cells; ++r) {
      for (int dz = 0; dz <= r; ++dz) {
        for (int dx = -r; dx <= r; ++dx) {
          for (int dy = -r; dy <= r; ++dy) {
            if (std::max({std::abs(dx), std::abs(dy), std::abs(dz)}) != r) {
              continue;
            }

            GridIndex c1{seed.x + dx, seed.y + dy, seed.z + dz};
            if (isCellTraversable(
                c1, robot_radius, require_ground_support, strict_direct_ground_support,
                support_xy_radius_cells, support_depth_cells))
            {
              out = c1;
              return true;
            }

            if (dz > 0) {
              GridIndex c2{seed.x + dx, seed.y + dy, seed.z - dz};
              if (isCellTraversable(
                  c2, robot_radius, require_ground_support, strict_direct_ground_support,
                  support_xy_radius_cells, support_depth_cells))
              {
                out = c2;
                return true;
              }
            }
          }
        }
      }
    }
    return false;
  }

  std::vector<GridIndex> make26Directions() const
  {
    std::vector<GridIndex> dirs;
    dirs.reserve(26);
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {
          if (dx == 0 && dy == 0 && dz == 0) {
            continue;
          }
          dirs.push_back(GridIndex{dx, dy, dz});
        }
      }
    }
    return dirs;
  }

  // 视线检测：a 到 b 之间按体素步进采样，全部可通行才返回 true
  bool lineOfSight(
    const GridIndex & a, const GridIndex & b, double robot_radius,
    bool require_ground_support, bool strict_direct_ground_support,
    int support_xy_radius_cells, int support_depth_cells) const
  {
    const int steps = std::max(
      std::abs(b.x - a.x), std::max(std::abs(b.y - a.y), std::abs(b.z - a.z)));
    if (steps <= 1) {
      return true;
    }
    // Dense sampling: half-cell steps so a diagonal segment cannot skip a
    // blocking voxel between lattice points.
    const double length = std::sqrt(
      static_cast<double>((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y) +
      (b.z - a.z) * (b.z - a.z)));
    const int dense = std::max(2, static_cast<int>(std::ceil(length * 2.0)));
    for (int i = 1; i < dense; ++i) {
      const double t = static_cast<double>(i) / dense;
      const GridIndex c{
        static_cast<int>(std::lround(a.x + (b.x - a.x) * t)),
        static_cast<int>(std::lround(a.y + (b.y - a.y) * t)),
        static_cast<int>(std::lround(a.z + (b.z - a.z) * t))};
      if (!isCellTraversable(
          c, robot_radius, require_ground_support, strict_direct_ground_support,
          support_xy_radius_cells, support_depth_cells))
      {
        return false;
      }
    }
    return true;
  }

  // 贪心路径简化：从当前锚点出发，找到最远可直达的点作为下一锚点
  std::vector<GridIndex> simplifyPath(
    const std::vector<GridIndex> & cells, double robot_radius,
    bool require_ground_support, bool strict_direct_ground_support,
    int support_xy_radius_cells, int support_depth_cells) const
  {
    if (cells.size() < 3) {
      return cells;
    }
    std::vector<GridIndex> out;
    out.push_back(cells.front());
    std::size_t anchor = 0;
    while (anchor + 1 < cells.size()) {
      std::size_t best = anchor + 1;
      // 从最远处往回找第一个可直达的点
      for (std::size_t j = cells.size() - 1; j > anchor + 1; --j) {
        if (lineOfSight(cells[anchor], cells[j], robot_radius, require_ground_support,
            strict_direct_ground_support, support_xy_radius_cells, support_depth_cells))
        {
          best = j;
          break;
        }
      }
      out.push_back(cells[best]);
      anchor = best;
    }
    return out;
  }

  std::vector<GridIndex> reconstructPath(
    const std::unordered_map<GridIndex, GridIndex, GridIndexHash> & came_from,
    GridIndex current) const
  {
    std::vector<GridIndex> path;
    path.push_back(current);
    while (came_from.find(current) != came_from.end()) {
      current = came_from.at(current);
      path.push_back(current);
    }
    std::reverse(path.begin(), path.end());
    return path;
  }

  bool planAndPublish()
  {
    const double robot_radius = get_parameter("robot_radius").as_double();
    const int max_iterations = get_parameter("max_iterations").as_int();
    const int snap_radius = get_parameter("snap_search_radius_cells").as_int();
    const bool require_ground_support = get_parameter("require_ground_support").as_bool();
    const bool strict_direct_ground_support =
      get_parameter("strict_direct_ground_support").as_bool();
    const int support_xy_radius_cells = get_parameter("ground_support_xy_radius_cells").as_int();
    const int support_depth_cells = get_parameter("ground_support_depth_cells").as_int();
    const bool enable_preblocked_costmap = get_parameter("enable_preblocked_costmap").as_bool();
    const double preblocked_costmap_weight = get_parameter("preblocked_costmap_weight").as_double();
    const bool enable_turn_penalty = get_parameter("enable_turn_penalty").as_bool();
    const double turn_penalty_weight = get_parameter("turn_penalty_weight").as_double();
    const std::string frame_id = get_parameter("frame_id").as_string();

    const GridIndex start_raw = worldToGrid(
      start_point_.point.x, start_point_.point.y, start_point_.point.z);
    const GridIndex goal_raw = worldToGrid(
      goal_point_.point.x, goal_point_.point.y, goal_point_.point.z);

    GridIndex start = start_raw;
    GridIndex goal = goal_raw;
    const bool start_ok = findNearestFreeCell(
      start_raw, robot_radius, snap_radius, require_ground_support, strict_direct_ground_support,
      support_xy_radius_cells, support_depth_cells, start);
    const bool goal_ok = findNearestFreeCell(
      goal_raw, robot_radius, snap_radius, require_ground_support, strict_direct_ground_support,
      support_xy_radius_cells, support_depth_cells, goal);

    if (!start_ok) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Start is occupied/out of map and no nearby free cell.");
      return false;
    }
    if (!goal_ok) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Goal is occupied/out of map and no nearby free cell.");
      return false;
    }

    if (!(start == start_raw)) {
      const auto p = gridToWorld(start);
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000, "Start snapped to free cell: [%.2f, %.2f, %.2f]",
        p.x(), p.y(), p.z());
    }
    if (!(goal == goal_raw)) {
      const auto p = gridToWorld(goal);
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000, "Goal snapped to free cell: [%.2f, %.2f, %.2f]",
        p.x(), p.y(), p.z());
    }

    // ---- 状态含来向的 A* ----
    using StateG = std::unordered_map<StateKey, double, StateKeyHash>;
    using StateParent = std::unordered_map<StateKey, StateKey, StateKeyHash>;
    struct SQueue
    {
      StateKey key;
      double f;
      double g;
    };
    struct SQueueCompare
    {
      bool operator()(const SQueue & a, const SQueue & b) const {return a.f > b.f;}
    };
    std::priority_queue<SQueue, std::vector<SQueue>, SQueueCompare> open_set;
    StateG g_score;
    StateParent came_from;
    std::unordered_set<StateKey, StateKeyHash> closed_set;

    const auto make_state = [](const GridIndex & pos, const GridIndex & dir) {
        return StateKey{pos.x, pos.y, pos.z, dir.x, dir.y, dir.z};
      };
    // 起始状态：来向 0 → 第一步不计转向
    const StateKey start_state = make_state(start, GridIndex{0, 0, 0});
    g_score[start_state] = 0.0;
    open_set.push(SQueue{start_state, euclidean(start, goal), 0.0});

    const std::vector<GridIndex> directions = make26Directions();
    int iters = 0;
    const int max_states = std::max(200000, max_iterations * 4);

    while (!open_set.empty() && iters < max_states) {
      const SQueue current = open_set.top();
      open_set.pop();
      ++iters;

      if (closed_set.find(current.key) != closed_set.end()) {
        continue;
      }
      closed_set.insert(current.key);

      const GridIndex current_pos{current.key.x, current.key.y, current.key.z};
      if (current_pos == goal) {
        // 回溯：从当前状态一路回到起点，按位置收集
        std::vector<GridIndex> cells;
        StateKey cursor = current.key;
        while (true) {
          cells.push_back(GridIndex{cursor.x, cursor.y, cursor.z});
          const auto parent = came_from.find(cursor);
          if (parent == came_from.end()) {
            break;
          }
          cursor = parent->second;
        }
        std::reverse(cells.begin(), cells.end());
        const std::size_t raw_size = cells.size();
        if (get_parameter("enable_path_simplify").as_bool()) {
          cells = simplifyPath(
            cells, robot_radius, require_ground_support, strict_direct_ground_support,
            support_xy_radius_cells, support_depth_cells);
        }
        publishPath(cells, frame_id);
        RCLCPP_INFO(
          get_logger(), "A* path found in %d states. raw=%zu simplified=%zu",
          iters, raw_size, cells.size());
        return true;
      }

      const GridIndex in_dir{current.key.dx, current.key.dy, current.key.dz};
      for (const auto & d : directions) {
        const GridIndex nbr{current_pos.x + d.x, current_pos.y + d.y, current_pos.z + d.z};
        if (!isCellTraversable(
            nbr, robot_radius, require_ground_support, strict_direct_ground_support,
            support_xy_radius_cells, support_depth_cells))
        {
          continue;
        }
        const StateKey nbr_state = make_state(nbr, d);
        if (closed_set.find(nbr_state) != closed_set.end()) {
          continue;
        }
        double tentative_g = current.g + euclidean(current_pos, nbr);
        if (enable_preblocked_costmap) {
          tentative_g += preblocked_costmap_weight * getPreblockedCost(nbr);
        }
        // 转向惩罚：与来向不同才计费（起始状态来向为 0，不计）
        if (enable_turn_penalty && !(in_dir.x == 0 && in_dir.y == 0 && in_dir.z == 0)) {
          if (in_dir.x != d.x || in_dir.y != d.y || in_dir.z != d.z) {
            const bool planar_turn = (in_dir.x != d.x) || (in_dir.y != d.y);
            if (planar_turn) {
              tentative_g += turn_penalty_weight;
            }
          }
        }
        auto g_it = g_score.find(nbr_state);
        if (g_it == g_score.end() || tentative_g < g_it->second) {
          came_from[nbr_state] = current.key;
          g_score[nbr_state] = tentative_g;
          open_set.push(SQueue{nbr_state, tentative_g + euclidean(nbr, goal), tentative_g});
        }
      }
    }

    return false;
  }

  void publishPath(const std::vector<GridIndex> & cells, const std::string & frame_id)
  {
    nav_msgs::msg::Path path_msg;
    path_msg.header.stamp = now();
    path_msg.header.frame_id = frame_id;
    path_msg.poses.reserve(cells.size());

    visualization_msgs::msg::Marker m;
    m.header = path_msg.header;
    m.ns = "jie_path";
    m.id = 0;
    m.type = visualization_msgs::msg::Marker::LINE_STRIP;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.scale.x = 0.32;
    m.color.r = 0.1F;
    m.color.g = 0.95F;
    m.color.b = 0.95F;
    m.color.a = 1.0F;
    m.pose.orientation.w = 1.0;

    for (std::size_t i = 0; i < cells.size(); ++i) {
      const auto & c = cells[i];
      const auto p = gridToWorld(c);

      geometry_msgs::msg::PoseStamped pose;
      pose.header = path_msg.header;
      pose.pose.position.x = p.x();
      pose.pose.position.y = p.y();
      pose.pose.position.z = p.z();
      pose.pose.orientation.w = 1.0;
      if (has_goal_pose_ && i + 1 == cells.size()) {
        pose.pose.orientation = goal_pose_.pose.orientation;
      }
      path_msg.poses.push_back(pose);

      geometry_msgs::msg::Point q;
      q.x = p.x();
      q.y = p.y();
      q.z = p.z();
      m.points.push_back(q);
    }

    path_pub_->publish(path_msg);
    path_marker_pub_->publish(m);
  }

  bool map_ready_;
  bool has_start_;
  bool has_goal_;
  bool has_goal_pose_{false};
  bool planning_in_progress_;
  bool replan_pending_ = false;
  std::uint64_t plan_seq_;
  std::uint64_t last_success_seq_;
  geometry_msgs::msg::PointStamped start_point_;
  geometry_msgs::msg::PointStamped goal_point_;
  geometry_msgs::msg::PoseStamped goal_pose_;
  std::shared_ptr<octomap::OcTree> octree_;
  std::unordered_set<GridIndex, GridIndexHash> traversable_cells_;
  std::unordered_set<GridIndex, GridIndexHash> preblocked_cells_;
  std::unordered_map<int64_t, int> height_map_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::TimerBase::SharedPtr rebuild_timer_;
  rclcpp::TimerBase::SharedPtr layer_republish_timer_;
  bool pending_rebuild_ = false;
  std::unordered_set<GridIndex, GridIndexHash> external_preblocked_cells_;
  std::unordered_map<GridIndex, double, GridIndexHash> preblocked_costmap_;
  std::uint64_t last_octomap_hash_{0};

  rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr octomap_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr start_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr workbench_plan_sub_;
  rclcpp::Subscription<visualization_msgs::msg::Marker>::SharedPtr external_preblocked_sub_;
  rclcpp::Subscription<visualization_msgs::msg::Marker>::SharedPtr edited_occupied_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr path_marker_pub_;
  rclcpp::Publisher<octomap_msgs::msg::Octomap>::SharedPtr octomap_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr preblocked_marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr traversable_marker_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr risk_cost_pub_;
  rclcpp::Service<jie_map_msgs::srv::GetNavigationMapMeta>::SharedPtr get_meta_srv_;
  rclcpp::Service<jie_map_msgs::srv::ExportNavigationSnapshot>::SharedPtr
    export_snapshot_srv_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<JiePathNode>());
  rclcpp::shutdown();
  return 0;
}
