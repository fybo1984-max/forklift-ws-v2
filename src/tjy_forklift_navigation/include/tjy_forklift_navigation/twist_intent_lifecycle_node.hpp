#ifndef TJY_FORKLIFT_NAVIGATION__TWIST_INTENT_LIFECYCLE_NODE_HPP_
#define TJY_FORKLIFT_NAVIGATION__TWIST_INTENT_LIFECYCLE_NODE_HPP_

#include <chrono>
#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/polygon.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_interfaces/msg/hardware_feedback.hpp"
#include "tjy_forklift_interfaces/msg/navigation_keepout_status.hpp"
#include "tjy_forklift_interfaces/msg/navigation_odometry_status.hpp"
#include "tjy_forklift_interfaces/msg/vehicle_intent.hpp"
#include "tjy_forklift_navigation/twist_intent_adapter.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"
#include "tjy_forklift_sensors/c32_self_filter.hpp"

namespace tjy_forklift_navigation
{

struct TwistIntentNodeConfig
{
  std::string cmd_vel_topic;
  std::string vehicle_intent_topic;
  std::string hardware_feedback_topic;
  std::string odometry_status_topic;
  std::string c32_scan_topic;
  std::string c32_scan_frame;
  std::string base_frame;
  std::string mission_load_state_topic;
  std::chrono::nanoseconds load_state_timeout{};
  std::vector<tjy_forklift_config::FootprintPoint> empty_planning_footprint;
  std::vector<tjy_forklift_config::FootprintPoint> loaded_planning_footprint;
  bool keepout_required{};
  std::string keepout_status_topic;
  std::string keepout_frame;
  std::chrono::nanoseconds publish_period{};
  std::chrono::nanoseconds odometry_status_timeout{};
  std::chrono::nanoseconds c32_scan_timeout{};
  std::chrono::nanoseconds keepout_status_timeout{};
  TwistIntentPolicy policy;
};

// 最终导航出口直接核验C32源时间和本机接收时间。坏帧或短时断流只产生
// 可自动恢复的PARK，不锁存故障，也不改变Nav2规划器和costmap。
class C32ScanInbox final
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;
  C32ScanInbox(std::string expected_frame, std::chrono::nanoseconds timeout);
  bool observe(
    const sensor_msgs::msg::LaserScan & message,
    const builtin_interfaces::msg::Time & ros_now,
    TimePoint received_at) noexcept;
  bool permits_motion(TimePoint now) const noexcept;

private:
  std::string expected_frame_;
  std::chrono::nanoseconds timeout_{};
  std::optional<std::int64_t> last_source_ns_;
  std::optional<TimePoint> source_at_;
  std::optional<TimePoint> received_at_;
};

// Keepout状态只在Navigation内部授予“mask仍有效”这一项许可。它不解释Mission、
// 不生成几何，也不能替代定位、安全门或唯一CAN owner。
class NavigationKeepoutStatusInbox final
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;
  NavigationKeepoutStatusInbox(
    bool required, std::string expected_frame, std::chrono::nanoseconds timeout);
  bool observe(
    const tjy_forklift_interfaces::msg::NavigationKeepoutStatus & message,
    TimePoint received_at) noexcept;
  bool permits_motion(TimePoint now) noexcept;
  bool fault_latched() const noexcept;

private:
  bool required_{};
  std::string expected_frame_;
  std::chrono::nanoseconds timeout_{};
  std::optional<tjy_forklift_interfaces::msg::NavigationKeepoutStatus> latest_;
  std::optional<TimePoint> received_at_;
  std::optional<TimePoint> last_time_;
  bool fault_latched_{false};
};

class NavigationOdometryStatusInbox final
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;
  NavigationOdometryStatusInbox(
    std::string expected_frame, std::chrono::nanoseconds timeout);
  bool observe(
    const tjy_forklift_interfaces::msg::NavigationOdometryStatus & message,
    TimePoint received_at) noexcept;
  bool permits_motion(TimePoint now) noexcept;
  bool fault_latched() const noexcept;
  std::uint64_t revision() const noexcept;

private:
  std::string expected_frame_;
  std::chrono::nanoseconds timeout_{};
  std::optional<tjy_forklift_interfaces::msg::NavigationOdometryStatus> latest_;
  std::optional<TimePoint> received_at_;
  std::optional<TimePoint> last_time_;
  bool fault_latched_{false};
};

// Builds a command boundary only from the two typed authoritative YAML views.
// It performs no ROS, filesystem, device, network or CAN operation.
TwistIntentNodeConfig make_twist_intent_node_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission,
  const tjy_forklift_sensors::SensorConfiguration & sensors);

// Ordinary navigation must leave enough room to resume after a Safety hold.
// Bounds are body-frame metres; Nav2 adds the existing costmap padding itself.
std::vector<tjy_forklift_config::FootprintPoint> navigation_planning_footprint(
  const std::vector<tjy_forklift_config::FootprintPoint> & physical,
  double longitudinal_clearance_m, double lateral_clearance_m);
bool navigation_uses_empty_footprint(
  tjy_forklift_sensors::C32LoadProfileDecision load) noexcept;

std::optional<IntentAuthority> decode_owner_authority_ack(
  const tjy_forklift_interfaces::msg::HardwareFeedback & message) noexcept;

tjy_forklift_interfaces::msg::VehicleIntent encode_navigation_intent(
  const NavigationIntent & intent);

// Library-only until the Phase 5 and bringup gates are accepted. This node
// publishes SI-unit intent; it cannot open CAN, acquire the owner lease or
// encode wire frames. Inactive/fault states continue revisioned PARK intents
// while the sole owner remains responsible for the physical CAN heartbeat.
class TwistIntentLifecycleNode final : public rclcpp_lifecycle::LifecycleNode
{
public:
  TwistIntentLifecycleNode(
    tjy_forklift_config::VehicleConfiguration vehicle,
    tjy_forklift_config::MissionConfiguration mission,
    tjy_forklift_sensors::SensorConfiguration sensors,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  TwistIntentLifecycleNode(const TwistIntentLifecycleNode &) = delete;
  TwistIntentLifecycleNode & operator=(const TwistIntentLifecycleNode &) = delete;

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
  void twist_callback(const geometry_msgs::msg::Twist & message) noexcept;
  void feedback_callback(
    const tjy_forklift_interfaces::msg::HardwareFeedback & message) noexcept;
  void odometry_status_callback(
    const tjy_forklift_interfaces::msg::NavigationOdometryStatus & message) noexcept;
  void c32_scan_callback(const sensor_msgs::msg::LaserScan & message) noexcept;
  void keepout_status_callback(
    const tjy_forklift_interfaces::msg::NavigationKeepoutStatus & message) noexcept;
  void heartbeat_callback() noexcept;
  void mission_load_callback(const tjy_forklift_interfaces::msg::MissionLoadState & message) noexcept;
  void publish_planning_footprint_locked(std::chrono::steady_clock::time_point now);
  std::optional<TwistIntentIssue> motion_hold_reason_locked(
    std::chrono::steady_clock::time_point now) noexcept;
  void publish_locked(const NavigationIntent & intent);
  void latch_runtime_fault_locked(const char * reason) noexcept;
  void reset_ros_resources_locked() noexcept;

  const TwistIntentNodeConfig config_;
  TwistIntentAdapter adapter_;
  NavigationOdometryStatusInbox odometry_status_inbox_;
  C32ScanInbox c32_scan_inbox_;
  NavigationKeepoutStatusInbox keepout_status_inbox_;
  tjy_forklift_sensors::C32MissionLoadInbox footprint_load_inbox_;
  std::array<rclcpp::Publisher<geometry_msgs::msg::Polygon>::SharedPtr, 2> footprint_publishers_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::MissionLoadState>::SharedPtr load_subscription_;
  std::optional<bool> last_footprint_empty_;
  std::mutex mutex_;
  rclcpp::Publisher<tjy_forklift_interfaces::msg::VehicleIntent>::SharedPtr publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_subscription_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::HardwareFeedback>::SharedPtr
    feedback_subscription_;
  rclcpp::Subscription<
    tjy_forklift_interfaces::msg::NavigationOdometryStatus>::SharedPtr
    odometry_status_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr c32_scan_subscription_;
  rclcpp::Subscription<
    tjy_forklift_interfaces::msg::NavigationKeepoutStatus>::SharedPtr
    keepout_status_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool configured_{false};
  bool lifecycle_active_{false};
  bool keepout_status_seen_after_activation_{false};
  bool runtime_fault_latched_{false};
  bool fault_logged_{false};
  std::optional<bool> last_logged_park_;
  std::optional<std::uint32_t> last_logged_issue_mask_;
};

}  // namespace tjy_forklift_navigation

#endif  // TJY_FORKLIFT_NAVIGATION__TWIST_INTENT_LIFECYCLE_NODE_HPP_
