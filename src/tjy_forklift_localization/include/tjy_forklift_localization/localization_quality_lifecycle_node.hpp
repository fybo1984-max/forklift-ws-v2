#ifndef TJY_FORKLIFT_LOCALIZATION__LOCALIZATION_QUALITY_LIFECYCLE_NODE_HPP_
#define TJY_FORKLIFT_LOCALIZATION__LOCALIZATION_QUALITY_LIFECYCLE_NODE_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "cartographer_ros_msgs/srv/read_metrics.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "tjy_forklift_interfaces/msg/localization_quality.hpp"
#include "tjy_forklift_localization/ros_localization_adapter.hpp"

namespace tjy_forklift_localization
{

enum class LocalizationRuntimeIssue : std::uint32_t
{
  kLifecycleInactive = 1U << 30U,
  kRuntimeFault = 1U << 31U,
};

constexpr std::uint32_t runtime_issue_bit(LocalizationRuntimeIssue issue)
{
  return static_cast<std::uint32_t>(issue);
}

struct LocalizationQualityNodeConfig
{
  std::string tracked_pose_topic;
  std::string diagnostics_topic;
  std::string quality_topic;
  LocalizationQualityPolicy quality_policy;
  std::chrono::nanoseconds heartbeat_period{};
};

// Validates an already-injected runtime contract. It reads no parameters or
// files, opens no ROS graph, and never substitutes missing values.
void validate_localization_quality_node_config(
  const LocalizationQualityNodeConfig & config);

// Only inter-submap constraints across trajectories prove the active trajectory
// is attached to the loaded frozen map. Search attempts/local scan scores do not.
bool cartographer_frozen_map_confirmed(
  const cartographer_ros_msgs::srv::ReadMetrics::Response & response) noexcept;

// Preserves adapter transitions behind the lifecycle hold. This prevents an
// unhealthy->healthy pulse from disappearing merely because the node was
// inactive for both states.
class LocalizationQualityPublicationGate
{
public:
  LocalizationQualityOutput compose(
    const LocalizationQualityOutput & adapter_output,
    bool lifecycle_active,
    bool runtime_fault) noexcept;

private:
  bool initialized_{};
  bool fault_latched_{};
  std::uint32_t last_mask_{};
  std::uint64_t last_source_revision_{};
  std::uint64_t publication_revision_{};
};

// The executable creates this node unconfigured. Subscriptions, timers and
// publishers are created only by a deliberate lifecycle configure transition;
// activation is a second explicit transition and never controls a vehicle.
class LocalizationQualityLifecycleNode final : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit LocalizationQualityLifecycleNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  LocalizationQualityLifecycleNode(const LocalizationQualityLifecycleNode &) = delete;
  LocalizationQualityLifecycleNode & operator=(
    const LocalizationQualityLifecycleNode &) = delete;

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
  LocalizationQualityNodeConfig read_required_config() const;
  void pose_callback(
    const geometry_msgs::msg::PoseStamped & message) noexcept;
  void heartbeat_callback() noexcept;
  void request_map_match_locked(std::chrono::steady_clock::time_point now);
  void publish_locked(
    const LocalizationQualityOutput & adapter_output);
  void latch_runtime_fault_locked(const char * reason) noexcept;
  void reset_ros_resources_locked() noexcept;

  std::mutex mutex_;
  std::unique_ptr<LocalizationRosAdapter> adapter_;
  std::unique_ptr<LocalizationQualityPublicationGate> publication_gate_;
  LocalizationQualityNodeConfig config_;
  rclcpp::Publisher<tjy_forklift_interfaces::msg::LocalizationQuality>::SharedPtr
    quality_publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    diagnostic_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
    pose_subscription_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::Client<cartographer_ros_msgs::srv::ReadMetrics>::SharedPtr metrics_client_;
  std::optional<std::chrono::steady_clock::time_point> metrics_requested_at_;
  std::optional<std::int64_t> metrics_request_id_;
  bool configured_{};
  bool lifecycle_active_{};
  bool runtime_fault_latched_{};
  bool fault_logged_{};
};

}  // namespace tjy_forklift_localization

#endif  // TJY_FORKLIFT_LOCALIZATION__LOCALIZATION_QUALITY_LIFECYCLE_NODE_HPP_
