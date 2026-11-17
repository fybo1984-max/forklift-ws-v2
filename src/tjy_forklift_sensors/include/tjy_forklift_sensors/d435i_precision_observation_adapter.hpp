#ifndef TJY_FORKLIFT_SENSORS__D435I_PRECISION_OBSERVATION_ADAPTER_HPP_
#define TJY_FORKLIFT_SENSORS__D435I_PRECISION_OBSERVATION_ADAPTER_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "tjy_forklift_interfaces/msg/pallet_face_observation.hpp"
#include "tjy_forklift_interfaces/msg/precision_geometry_observation.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_sensors
{

struct D435iDesiredFaceTarget
{
  // Metres and REP-103 radians in base_footprint. Errors are measured minus
  // desired so their sign is directly usable by the straight approach policy.
  double longitudinal_m{};
  double lateral_m{};
  double yaw_rad{};
};

struct D435iPrecisionAdapterConfig
{
  bool enabled{false};
  std::string expected_frame_id;
  std::chrono::steady_clock::duration source_timeout{};
  std::optional<D435iDesiredFaceTarget> desired_face;
};

D435iPrecisionAdapterConfig make_d435i_precision_adapter_config(
  const SensorConfiguration & sensors);

enum class PrecisionObservationState
{
  kDisabled,
  kInactive,
  kAwaitingObservation,
  kFresh,
  kSourceUnavailable,
  kStale,
  kFault,
};

struct PrecisionObservationSnapshot
{
  PrecisionObservationState state{PrecisionObservationState::kDisabled};
  tjy_forklift_interfaces::msg::PrecisionGeometryObservation message;
};

// This adapter converts a typed detector face pose into body-frame errors
// against one reviewed desired face. It does not detect pallets, bind mission
// identity, infer physical fork state, publish motion intent, or access CAN.
class D435iPrecisionObservationAdapter final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  explicit D435iPrecisionObservationAdapter(D435iPrecisionAdapterConfig config);

  void set_lifecycle_active(bool active, TimePoint now) noexcept;
  bool observe(
    const tjy_forklift_interfaces::msg::PalletFaceObservation & input,
    TimePoint received_at) noexcept;
  PrecisionObservationSnapshot tick(TimePoint now) noexcept;
  PrecisionObservationSnapshot snapshot() const;

private:
  bool advance_clock(TimePoint now) noexcept;
  void publish_invalid(PrecisionObservationState state, const char * detail) noexcept;
  void advance_revision() noexcept;

  const D435iPrecisionAdapterConfig config_;
  PrecisionObservationSnapshot snapshot_;
  TimePoint last_clock_observation_{};
  TimePoint last_received_at_{};
  std::int64_t last_source_stamp_ns_{};
  std::uint64_t last_source_revision_{};
  bool clock_observed_{false};
  bool received_{false};
  bool lifecycle_active_{false};
};

const char * precision_observation_state_name(PrecisionObservationState state) noexcept;

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__D435I_PRECISION_OBSERVATION_ADAPTER_HPP_
