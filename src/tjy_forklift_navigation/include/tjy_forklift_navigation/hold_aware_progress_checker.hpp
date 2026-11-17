#ifndef TJY_FORKLIFT_NAVIGATION__HOLD_AWARE_PROGRESS_CHECKER_HPP_
#define TJY_FORKLIFT_NAVIGATION__HOLD_AWARE_PROGRESS_CHECKER_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/progress_checker.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "tjy_forklift_interfaces/msg/safety_gate.hpp"

namespace tjy_forklift_navigation
{

struct HoldAwareProgressConfig
{
  // Position is metres in the configured Nav2 local-costmap frame. Durations
  // use local steady-clock receipt time, never ROS header time.
  std::string expected_pose_frame;
  std::string expected_safety_frame;
  double required_movement_radius_m{};
  std::chrono::nanoseconds movement_time_allowance{};
  std::chrono::nanoseconds safety_gate_timeout{};
};

struct ProgressDecision
{
  bool progress_ok{true};
  bool timer_paused{true};
  bool gate_fresh{false};
  bool fault_latched{false};
  std::chrono::nanoseconds active_elapsed{};
};

// Preserves the active Nav2 action while the independently enforced
// SafetyGate parks the vehicle. It never grants motion or publishes commands.
// Missing, stale or holding input pauses progress time; malformed input latches
// failure so Nav2 cannot silently retain a goal behind a contradictory gate.
class HoldAwareProgressCore final
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;

  explicit HoldAwareProgressCore(HoldAwareProgressConfig config);

  bool observe_gate(
    const tjy_forklift_interfaces::msg::SafetyGate & gate,
    TimePoint received_at) noexcept;
  ProgressDecision check(
    const geometry_msgs::msg::PoseStamped & pose, TimePoint now) noexcept;
  void reset_progress() noexcept;

private:
  bool valid_pose(const geometry_msgs::msg::PoseStamped & pose) const noexcept;
  bool gate_fresh(TimePoint now) const noexcept;
  void latch_fault() noexcept;

  HoldAwareProgressConfig config_;
  std::optional<tjy_forklift_interfaces::msg::SafetyGate> gate_;
  std::optional<TimePoint> gate_received_at_;
  std::optional<TimePoint> last_time_;
  std::optional<TimePoint> last_check_time_;
  std::optional<double> baseline_x_m_;
  std::optional<double> baseline_y_m_;
  std::chrono::nanoseconds active_elapsed_{};
  bool previous_interval_active_{false};
  bool fault_latched_{false};
};

// Parameters have no fallback field values. The Nav2 parameter renderer must
// inject them from vehicle.yaml and mission.yaml before plugin initialization.
class HoldAwareProgressChecker final : public nav2_core::ProgressChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name) override;
  bool check(geometry_msgs::msg::PoseStamped & current_pose) override;
  void reset() override;

private:
  void gate_callback(
    const tjy_forklift_interfaces::msg::SafetyGate::ConstSharedPtr message) noexcept;

  std::mutex mutex_;
  std::unique_ptr<HoldAwareProgressCore> core_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::SafetyGate>::SharedPtr
    gate_subscription_;
  rclcpp::Logger logger_{rclcpp::get_logger("forklift_hold_aware_progress_checker")};
  bool fault_logged_{false};
};

}  // namespace tjy_forklift_navigation

#endif  // TJY_FORKLIFT_NAVIGATION__HOLD_AWARE_PROGRESS_CHECKER_HPP_
