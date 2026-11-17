#ifndef TJY_FORKLIFT_LOCALIZATION__LOCALIZATION_RUNTIME_LIFECYCLE_NODE_HPP_
#define TJY_FORKLIFT_LOCALIZATION__LOCALIZATION_RUNTIME_LIFECYCLE_NODE_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "cartographer_ros_msgs/srv/start_trajectory.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "tjy_forklift_interfaces/msg/localization_quality.hpp"
#include "tjy_forklift_interfaces/msg/bringup_readiness.hpp"
#include "tjy_forklift_localization/localization_readiness.hpp"
#include "tjy_forklift_localization/localization_runtime_evidence.hpp"
#include "tjy_forklift_localization/ros_localization_adapter.hpp"

namespace tjy_forklift_localization
{

struct CartographerTrajectoryStartConfig
{
  std::string service_name;
  std::string configuration_directory;
  std::string configuration_basename;
  // Cartographer seeds its tracking frame in the frozen trajectory's map.
  // Position is metres and yaw is REP-103 radians.
  double tracking_x_m{};
  double tracking_y_m{};
  double tracking_z_m{};
  double tracking_yaw_rad{};
  std::int32_t relative_to_trajectory_id{};
};

void validate_cartographer_trajectory_start_config(
  const CartographerTrajectoryStartConfig & config);
cartographer_ros_msgs::srv::StartTrajectory::Request
make_cartographer_start_trajectory_request(
  const CartographerTrajectoryStartConfig & config);

struct LocalizationRuntimeNodeConfig
{
  std::string tracked_pose_topic;
  std::string quality_topic;
  std::string diagnostics_topic;
  std::string map_frame;
  std::string odom_frame;
  std::string base_frame;
  std::string cartographer_node_fqn;
  std::string quality_node_fqn;
  std::chrono::nanoseconds maximum_age{};
  std::chrono::nanoseconds heartbeat_period{};
  CartographerTrajectoryStartConfig trajectory_start;
};

struct LocalizationReadinessNodeConfig
{
  std::string topic;
  std::chrono::nanoseconds heartbeat_period{};
  LocalizationReadinessGateLevel gate_level{
    LocalizationReadinessGateLevel::kOfflineAccepted};
};

void validate_localization_runtime_node_config(
  const LocalizationRuntimeNodeConfig & config);
void validate_localization_readiness_node_config(
  const LocalizationReadinessNodeConfig & config);
LocalizationReadinessRuntimeState localization_runtime_state_from_lifecycle(
  std::uint8_t lifecycle_state_id) noexcept;
tjy_forklift_interfaces::msg::BringupReadiness make_localization_readiness_message(
  const LocalizationReadinessReport & report,
  const builtin_interfaces::msg::Time & stamp) noexcept;

// Aggregate lifecycle evidence for the complete frozen-map runtime. This node
// never grants motion. ACTIVE only opens the module-start boundary; readiness
// stays unhealthy until the exact Cartographer and quality nodes, raw tracked
// pose, validated quality heartbeat and map->odom->base TF chain are fresh.
class LocalizationRuntimeLifecycleNode final :
  public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit LocalizationRuntimeLifecycleNode(
    LocalizationReadinessNodeConfig readiness_config,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

protected:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & state) override;

private:
  LocalizationRuntimeNodeConfig read_required_config() const;
  void tracked_pose_callback(
    const geometry_msgs::msg::PoseStamped & message) noexcept;
  void quality_callback(
    const tjy_forklift_interfaces::msg::LocalizationQuality & message) noexcept;
  void heartbeat_callback() noexcept;
  void maybe_start_cartographer_locked() noexcept;
  void trajectory_start_response(
    rclcpp::Client<cartographer_ros_msgs::srv::StartTrajectory>::SharedFuture future) noexcept;
  void refresh_graph_and_tf_locked(
    std::chrono::steady_clock::time_point steady_now) noexcept;
  void publish_locked(std::chrono::steady_clock::time_point steady_now) noexcept;
  void publish_readiness_locked(
    const LocalizationRuntimeEvidenceSnapshot & snapshot) noexcept;
  void reset_ros_resources_locked() noexcept;

  const LocalizationReadinessNodeConfig readiness_config_;
  std::mutex mutex_;
  LocalizationRuntimeNodeConfig config_;
  std::unique_ptr<LocalizationRuntimeEvidence> evidence_;
  std::unique_ptr<LocalizationRosAdapter> raw_pose_adapter_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    diagnostic_publisher_;
  rclcpp::Publisher<tjy_forklift_interfaces::msg::BringupReadiness>::SharedPtr
    readiness_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
    tracked_pose_subscription_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::LocalizationQuality>::SharedPtr
    quality_subscription_;
  rclcpp::Client<cartographer_ros_msgs::srv::StartTrajectory>::SharedPtr
    trajectory_start_client_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  LocalizationReadinessPublicationGate readiness_gate_;
  bool configured_{false};
  bool lifecycle_active_{false};
  bool trajectory_start_requested_{false};
  bool trajectory_started_{false};
  std::string trajectory_start_detail_{"not requested"};
};

}  // namespace tjy_forklift_localization

#endif  // TJY_FORKLIFT_LOCALIZATION__LOCALIZATION_RUNTIME_LIFECYCLE_NODE_HPP_
