#ifndef TJY_FORKLIFT_DOCKING__PRECISION_OBSERVATION_IDENTITY_BINDER_HPP_
#define TJY_FORKLIFT_DOCKING__PRECISION_OBSERVATION_IDENTITY_BINDER_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_interfaces/action/precision_dock.hpp"
#include "tjy_forklift_interfaces/msg/bound_precision_geometry.hpp"
#include "tjy_forklift_interfaces/msg/precision_geometry_observation.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

#include "tjy_forklift_docking/docking_action_contract.hpp"

namespace tjy_forklift_docking
{

struct PrecisionObservationBindingConfig
{
  bool enabled{false};
  std::string expected_frame_id;
  std::chrono::steady_clock::duration source_timeout{};
};

PrecisionObservationBindingConfig make_precision_observation_binding_config(
  const tjy_forklift_config::MissionConfiguration & mission,
  const tjy_forklift_sensors::SensorConfiguration & sensors);

enum class PrecisionObservationBindingState
{
  kDisabled,
  kInactive,
  kAwaitingGoal,
  kAwaitingObservation,
  kFresh,
  kSourceUnavailable,
  kStale,
  kFault,
};

struct PrecisionObservationBindingSnapshot
{
  PrecisionObservationBindingState state{PrecisionObservationBindingState::kDisabled};
  tjy_forklift_interfaces::msg::BoundPrecisionGeometry message;
};

// Adds the identity of one active PrecisionDock approach/insertion to observation-only
// geometry. It cannot create physical contact, insertion, lift, or load facts
// because its output type has no such fields. A future action server must merge
// this output with sole-owner feedback before constructing transfer facts.
class PrecisionObservationIdentityBinder final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  explicit PrecisionObservationIdentityBinder(PrecisionObservationBindingConfig config);

  bool set_lifecycle_active(bool active, TimePoint now) noexcept;
  bool bind_active_goal(
    const DockingDecision & decision,
    const tjy_forklift_interfaces::action::PrecisionDock::Goal & goal,
    TimePoint now) noexcept;
  bool release_active_goal(DockingActionIdentity identity, TimePoint now) noexcept;
  bool observe(
    const tjy_forklift_interfaces::msg::PrecisionGeometryObservation & observation,
    TimePoint received_at) noexcept;
  PrecisionObservationBindingSnapshot tick(TimePoint now) noexcept;
  PrecisionObservationBindingSnapshot snapshot() const;

private:
  bool advance_clock(TimePoint now) noexcept;
  void publish_invalid(
    PrecisionObservationBindingState state, const char * detail,
    bool preserve_identity) noexcept;
  void advance_binding_revision() noexcept;

  const PrecisionObservationBindingConfig config_;
  PrecisionObservationBindingSnapshot snapshot_;
  std::optional<DockingActionIdentity> active_identity_;
  std::optional<TimePoint> last_fresh_received_at_;
  TimePoint last_clock_observation_{};
  std::int64_t last_valid_source_stamp_ns_{};
  std::uint64_t last_source_revision_{};
  std::uint64_t source_revision_floor_{};
  bool lifecycle_active_{false};
  bool clock_observed_{false};
};

const char * precision_observation_binding_state_name(
  PrecisionObservationBindingState state) noexcept;

}  // namespace tjy_forklift_docking

#endif  // TJY_FORKLIFT_DOCKING__PRECISION_OBSERVATION_IDENTITY_BINDER_HPP_
