#ifndef TJY_FORKLIFT_DOCKING__PRECISION_DOCK_SERVER_CORE_HPP_
#define TJY_FORKLIFT_DOCKING__PRECISION_DOCK_SERVER_CORE_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_interfaces/action/precision_dock.hpp"
#include "tjy_forklift_interfaces/msg/bound_precision_geometry.hpp"
#include "tjy_forklift_interfaces/msg/docking_transfer_status.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

#include "tjy_forklift_docking/docking_action_contract.hpp"

namespace tjy_forklift_docking
{

struct PrecisionDockServerConfig
{
  bool enabled{false};
  std::string expected_geometry_frame;
  std::chrono::steady_clock::duration geometry_timeout{};
  std::chrono::steady_clock::duration physical_timeout{};
  std::uint32_t stable_observations_required{};
  double longitudinal_tolerance_m{};
  double pickup_lateral_tolerance_m{};
  double pickup_heading_limit_rad{};
  bool pickup_heading_limit_exclusive{true};
  double placement_center_tolerance_m{};
  double placement_yaw_tolerance_rad{};
};

PrecisionDockServerConfig make_precision_dock_server_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission,
  const tjy_forklift_sensors::SensorConfiguration & sensors);

enum class PrecisionDockServerState
{
  kDisabled,
  kInactive,
  kIdle,
  kAwaitingSources,
  kExecuting,
  kSucceeded,
  kOperationalHold,
  kManualReviewHold,
  kFault,
};

struct PrecisionDockServerSnapshot
{
  PrecisionDockServerState state{PrecisionDockServerState::kDisabled};
  std::optional<tjy_forklift_interfaces::action::PrecisionDock::Goal> active_goal;
  std::optional<tjy_forklift_interfaces::action::PrecisionDock::Feedback> feedback;
  std::optional<tjy_forklift_interfaces::action::PrecisionDock::Result> result;
  bool task_preserved{false};
  bool process_should_exit{false};
  std::string detail;
};

// Offline action-server policy boundary. Geometry and physical state enter on
// separate typed paths so perception cannot manufacture contact, insertion,
// lift or load facts. The physical input must eventually be injected by the
// sole dual-CAN owner; this core deliberately creates no ROS endpoint, motion
// intent, CAN socket or actuator command.
class PrecisionDockActionServerCore final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  PrecisionDockActionServerCore(
    tjy_forklift_config::VehicleConfiguration vehicle,
    tjy_forklift_config::MissionConfiguration mission,
    tjy_forklift_sensors::SensorConfiguration sensors);

  bool set_lifecycle_active(bool active, TimePoint now) noexcept;
  bool accept_goal(
    const tjy_forklift_interfaces::action::PrecisionDock::Goal & goal,
    TimePoint now) noexcept;
  // Cancellation is reusable only for the pre-contact pickup approach. Any
  // loaded approach or fork insertion/withdrawal is physically irreversible
  // and therefore remains latched for attended review instead of being reset.
  bool cancel_goal(DockingActionIdentity identity, TimePoint now) noexcept;
  bool release_goal(DockingActionIdentity identity, TimePoint now) noexcept;
  bool observe_bound_geometry(
    const tjy_forklift_interfaces::msg::BoundPrecisionGeometry & geometry,
    TimePoint received_at) noexcept;
  bool observe_owner_physical(
    const tjy_forklift_interfaces::msg::DockingTransferStatus & physical,
    TimePoint received_at) noexcept;
  PrecisionDockServerSnapshot tick(TimePoint now) noexcept;
  PrecisionDockServerSnapshot snapshot() const;

private:
  bool advance_clock(TimePoint now) noexcept;
  bool goal_matches_reviewed_contract(
    const tjy_forklift_interfaces::action::PrecisionDock::Goal & goal) const;
  bool identity_matches(std::uint64_t epoch, std::uint64_t token) const noexcept;
  bool identity_is_new(std::uint64_t epoch, std::uint64_t token) const noexcept;
  bool maneuver_is_irreversible() const noexcept;
  bool physical_state_allowed(
    const tjy_forklift_interfaces::msg::DockingTransferStatus & physical) noexcept;
  void maybe_publish_approach_feedback(TimePoint now) noexcept;
  void publish_transfer_feedback(
    const tjy_forklift_interfaces::msg::DockingTransferStatus & physical) noexcept;
  void succeed(const char * detail) noexcept;
  void enter_operational_hold(const char * detail) noexcept;
  void enter_manual_review(const char * detail) noexcept;
  void reset_active_samples() noexcept;

  const tjy_forklift_config::VehicleConfiguration vehicle_;
  const tjy_forklift_config::MissionConfiguration mission_;
  const PrecisionDockServerConfig config_;
  PrecisionDockServerState state_{PrecisionDockServerState::kDisabled};
  std::string detail_;
  std::optional<tjy_forklift_interfaces::action::PrecisionDock::Goal> active_goal_;
  std::optional<tjy_forklift_interfaces::msg::BoundPrecisionGeometry> geometry_;
  std::optional<tjy_forklift_interfaces::msg::DockingTransferStatus> physical_;
  std::optional<tjy_forklift_interfaces::action::PrecisionDock::Feedback> feedback_;
  std::optional<tjy_forklift_interfaces::action::PrecisionDock::Result> result_;
  std::optional<TimePoint> goal_accepted_at_;
  std::optional<TimePoint> geometry_received_at_;
  std::optional<TimePoint> physical_received_at_;
  TimePoint last_clock_observation_{};
  std::uint64_t last_accepted_epoch_{};
  std::uint64_t last_accepted_token_{};
  std::uint64_t last_binding_revision_{};
  std::uint64_t last_source_observation_revision_{};
  std::uint64_t last_physical_revision_{};
  std::uint32_t stable_observations_{};
  bool lifecycle_active_{false};
  bool clock_observed_{false};
};

const char * precision_dock_server_state_name(PrecisionDockServerState state) noexcept;

}  // namespace tjy_forklift_docking

#endif  // TJY_FORKLIFT_DOCKING__PRECISION_DOCK_SERVER_CORE_HPP_
