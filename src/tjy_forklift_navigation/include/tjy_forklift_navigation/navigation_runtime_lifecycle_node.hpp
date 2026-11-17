#ifndef TJY_FORKLIFT_NAVIGATION__NAVIGATION_RUNTIME_LIFECYCLE_NODE_HPP_
#define TJY_FORKLIFT_NAVIGATION__NAVIGATION_RUNTIME_LIFECYCLE_NODE_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_interfaces/msg/bringup_readiness.hpp"
#include "tjy_forklift_interfaces/msg/navigation_keepout_status.hpp"
#include "tjy_forklift_interfaces/msg/navigation_odometry_status.hpp"
#include "tjy_forklift_navigation/navigation_readiness.hpp"
#include "tjy_forklift_navigation/navigation_runtime_evidence.hpp"

namespace tjy_forklift_navigation
{

struct NavigationRuntimeNodeConfig
{
  std::string odometry_status_topic;
  std::string keepout_status_topic;
  std::string diagnostics_topic;
  std::string readiness_topic;
  std::string expected_base_frame;
  std::string expected_map_frame;
  bool keepout_status_required{false};
  std::array<std::string, kNavigationRuntimeChildCount> child_node_fqns;
  std::uint32_t required_child_mask{kNavigationRuntimeRequiredMask};
  std::chrono::nanoseconds maximum_age{};
  std::chrono::nanoseconds poll_period{};
  NavigationReadinessGateLevel gate_level{
    NavigationReadinessGateLevel::kOfflineAccepted};
};

NavigationRuntimeNodeConfig make_navigation_runtime_node_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission);
NavigationReadinessRuntimeState navigation_runtime_state_from_lifecycle(
  std::uint8_t lifecycle_state_id) noexcept;
tjy_forklift_interfaces::msg::BringupReadiness make_navigation_readiness_message(
  const NavigationReadinessReport & report,
  const builtin_interfaces::msg::Time & stamp) noexcept;

// Read-only aggregate evidence for the complete navigation module. It calls
// the official lifecycle GetState services and consumes the measured control
// odometry status; it never transitions a child, publishes authority/intent,
// opens CAN, or grants motion.
class NavigationRuntimeLifecycleNode final :
  public rclcpp_lifecycle::LifecycleNode
{
public:
  NavigationRuntimeLifecycleNode(
    tjy_forklift_config::VehicleConfiguration vehicle,
    tjy_forklift_config::MissionConfiguration mission,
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
  using GetState = lifecycle_msgs::srv::GetState;
  using StateClient = rclcpp::Client<GetState>;

  void odometry_status_callback(
    const tjy_forklift_interfaces::msg::NavigationOdometryStatus & message) noexcept;
  void keepout_status_callback(
    const tjy_forklift_interfaces::msg::NavigationKeepoutStatus & message) noexcept;
  void heartbeat_callback() noexcept;
  void refresh_graph_locked(
    NavigationRuntimeEvidence::TimePoint steady_now) noexcept;
  void poll_child_states_locked(
    NavigationRuntimeEvidence::TimePoint steady_now) noexcept;
  void state_response_callback(
    std::size_t child_index, std::uint64_t round_revision,
    StateClient::SharedFuture future) noexcept;
  void publish_locked(NavigationRuntimeEvidence::TimePoint steady_now) noexcept;
  void publish_readiness_locked(
    const NavigationRuntimeEvidenceSnapshot & snapshot) noexcept;
  void reset_ros_resources_locked() noexcept;

  const NavigationRuntimeNodeConfig config_;
  std::mutex mutex_;
  std::unique_ptr<NavigationRuntimeEvidence> evidence_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    diagnostic_publisher_;
  rclcpp::Publisher<tjy_forklift_interfaces::msg::BringupReadiness>::SharedPtr
    readiness_publisher_;
  rclcpp::Subscription<
    tjy_forklift_interfaces::msg::NavigationOdometryStatus>::SharedPtr
    odometry_status_subscription_;
  rclcpp::Subscription<
    tjy_forklift_interfaces::msg::NavigationKeepoutStatus>::SharedPtr
    keepout_status_subscription_;
  std::array<StateClient::SharedPtr, kNavigationRuntimeChildCount> state_clients_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  std::array<bool, kNavigationRuntimeChildCount> round_received_{};
  std::uint32_t round_active_mask_{};
  std::size_t round_remaining_{};
  std::uint64_t active_round_revision_{};
  std::uint64_t next_round_revision_{1U};
  NavigationRuntimeEvidence::TimePoint round_started_at_{};
  NavigationReadinessPublicationGate readiness_gate_;
  bool configured_{false};
  bool lifecycle_active_{false};
};

}  // namespace tjy_forklift_navigation

#endif  // TJY_FORKLIFT_NAVIGATION__NAVIGATION_RUNTIME_LIFECYCLE_NODE_HPP_
