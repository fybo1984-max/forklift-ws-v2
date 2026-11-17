#ifndef TJY_FORKLIFT_SAFETY__SAFETY_GATE_LIFECYCLE_NODE_HPP_
#define TJY_FORKLIFT_SAFETY__SAFETY_GATE_LIFECYCLE_NODE_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_interfaces/msg/bringup_readiness.hpp"
#include "tjy_forklift_interfaces/msg/hardware_feedback.hpp"
#include "tjy_forklift_interfaces/msg/mission_load_state.hpp"
#include "tjy_forklift_interfaces/msg/olei_sensor_health.hpp"
#include "tjy_forklift_interfaces/msg/pallet_face_observation.hpp"
#include "tjy_forklift_interfaces/msg/safety_context.hpp"
#include "tjy_forklift_interfaces/msg/safety_gate.hpp"
#include "tjy_forklift_safety/olei_scan_adapter.hpp"
#include "tjy_forklift_safety/target_pallet_filter.hpp"
#include "tjy_forklift_safety/safety_readiness.hpp"
#include "tjy_forklift_safety/safety_gate_runtime.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_safety
{

struct SafetyGateNodeConfig
{
  std::string base_frame;
  std::string safety_gate_topic;
  std::string safety_context_topic;
  std::string hardware_feedback_topic;
  std::string mission_load_state_topic;
  std::string target_pallet_observation_topic;
  bool olei_collision_enabled{};
  std::array<std::string, kOleiSensorCount> olei_health_topics;
  std::chrono::nanoseconds context_timeout{};
  std::chrono::nanoseconds hardware_feedback_timeout{};
  std::chrono::nanoseconds stationary_confirmation_duration{};
  std::chrono::nanoseconds heartbeat_period{};
};

struct SafetyReadinessNodeConfig
{
  std::string topic;
  std::chrono::nanoseconds heartbeat_period{};
  std::chrono::nanoseconds gate_publication_timeout{};
  SafetyReadinessGateLevel gate_level{SafetyReadinessGateLevel::kOfflineAccepted};
};

// Builds the runtime contract exclusively from vehicle.yaml and sensors.yaml.
// It opens no ROS graph, network socket, CAN interface, or device.
SafetyGateNodeConfig make_safety_gate_node_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_sensors::SensorConfiguration & sensors,
  const tjy_forklift_config::MissionConfiguration & mission);
SafetyReadinessNodeConfig make_safety_readiness_node_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_sensors::SensorConfiguration & sensors,
  const tjy_forklift_config::MissionConfiguration & mission);
void validate_safety_readiness_node_config(
  const SafetyReadinessNodeConfig & config);
SafetyReadinessRuntimeState safety_runtime_state_from_lifecycle(
  std::uint8_t lifecycle_state_id) noexcept;
tjy_forklift_interfaces::msg::BringupReadiness make_safety_readiness_message(
  const SafetyReadinessReport & report,
  const builtin_interfaces::msg::Time & stamp) noexcept;

// The installed executable creates this node unconfigured. Only an explicit
// lifecycle transition creates subscriptions and begins publishing typed gate
// heartbeats; missing lifecycle orchestration therefore remains fail-closed.
class SafetyGateLifecycleNode final : public rclcpp_lifecycle::LifecycleNode
{
public:
  SafetyGateLifecycleNode(
    tjy_forklift_config::VehicleConfiguration vehicle,
    tjy_forklift_sensors::SensorConfiguration sensors,
    tjy_forklift_config::MissionConfiguration mission,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  // Transitional overload used by the authoritative runtime wiring. The
  // legacy overload remains only until the three explicit YAML acceptance
  // keys are admitted by the shared configuration checkpoint.
  SafetyGateLifecycleNode(
    tjy_forklift_config::VehicleConfiguration vehicle,
    tjy_forklift_sensors::SensorConfiguration sensors,
    tjy_forklift_config::MissionConfiguration mission,
    SafetyReadinessNodeConfig readiness,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  SafetyGateLifecycleNode(const SafetyGateLifecycleNode &) = delete;
  SafetyGateLifecycleNode & operator=(const SafetyGateLifecycleNode &) = delete;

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
  void scan_callback(
    SensorIndex sensor, const sensor_msgs::msg::LaserScan & message) noexcept;
  void context_callback(
    const tjy_forklift_interfaces::msg::SafetyContext & message) noexcept;
  void hardware_callback(
    const tjy_forklift_interfaces::msg::HardwareFeedback & message) noexcept;
  void mission_callback(
    const tjy_forklift_interfaces::msg::MissionLoadState & message) noexcept;
  void target_observation_callback(
    const tjy_forklift_interfaces::msg::PalletFaceObservation & message) noexcept;
  void health_callback(
    SensorIndex sensor,
    const tjy_forklift_interfaces::msg::OleiSensorHealth & message) noexcept;
  void heartbeat_callback() noexcept;
  void readiness_heartbeat_callback() noexcept;
  void publish_gate_locked(NearFieldGuard::TimePoint steady_now);
  void publish_readiness_locked(NearFieldGuard::TimePoint steady_now) noexcept;
  void latch_runtime_fault_locked(const char * reason) noexcept;
  void reset_ros_resources_locked() noexcept;

  const SafetyGateNodeConfig config_;
  std::optional<SafetyReadinessNodeConfig> readiness_config_;
  OleiScanAdapter scan_adapter_;
  TargetPalletFilter target_pallet_filter_;
  OleiHealthInbox health_inbox_;
  SafetyContextInbox context_inbox_;
  HardwareStationaryInbox stationary_inbox_;
  SafetyGateComposer composer_;
  std::mutex mutex_;

  rclcpp::Publisher<tjy_forklift_interfaces::msg::SafetyGate>::SharedPtr
    gate_publisher_;
  rclcpp::Publisher<tjy_forklift_interfaces::msg::BringupReadiness>::SharedPtr
    readiness_publisher_;
  std::array<rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr,
    kOleiSensorCount> scan_subscriptions_;
  std::array<rclcpp::Subscription<
      tjy_forklift_interfaces::msg::OleiSensorHealth>::SharedPtr,
    kOleiSensorCount> health_subscriptions_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::SafetyContext>::SharedPtr
    context_subscription_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::HardwareFeedback>::SharedPtr
    hardware_subscription_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::MissionLoadState>::SharedPtr
    mission_subscription_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::PalletFaceObservation>::SharedPtr
    target_observation_subscription_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::PalletTargetEvidence>::SharedPtr
    target_tracking_subscription_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::TimerBase::SharedPtr readiness_timer_;
  SafetyReadinessPublicationGate readiness_gate_;
  NearFieldSafetyGateContribution latest_near_field_;
  SafetyContextDecision latest_context_;
  StationaryFeedbackDecision latest_stationary_;
  OleiHealthDecision latest_health_;
  bool swept_envelope_valid_{false};
  std::optional<NearFieldGuard::TimePoint> last_gate_publication_;
  bool configured_{false};
  bool lifecycle_active_{false};
  bool fault_logged_{false};
};

}  // namespace tjy_forklift_safety

#endif  // TJY_FORKLIFT_SAFETY__SAFETY_GATE_LIFECYCLE_NODE_HPP_
