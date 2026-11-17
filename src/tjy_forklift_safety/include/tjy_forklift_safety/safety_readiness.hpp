#ifndef TJY_FORKLIFT_SAFETY__SAFETY_READINESS_HPP_
#define TJY_FORKLIFT_SAFETY__SAFETY_READINESS_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "builtin_interfaces/msg/time.hpp"
#include "tjy_forklift_interfaces/msg/olei_sensor_health.hpp"
#include "tjy_forklift_safety/near_field_guard.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_safety
{

enum class SafetyReadinessGateLevel : std::uint8_t
{
  kMissing = 0U,
  kOfflineAccepted = 1U,
  kFieldAccepted = 2U,
};

enum class SafetyReadinessRuntimeState : std::uint8_t
{
  kUnknown = 0U,
  kUnconfigured = 1U,
  kInactive = 2U,
  kActive = 3U,
  kFault = 4U,
};

// These inputs are an integration contract for three explicit acceptance
// records, one in each authoritative YAML file. The parser wiring is added
// only after those schema keys are admitted; runtime enable switches must not
// be substituted for attended field acceptance.
struct SafetyFieldGateInputs
{
  bool vehicle_owner_field_accepted{false};       // vehicle.yaml
  bool olei_near_field_accepted{false};           // sensors.yaml
  bool safety_topology_field_accepted{false};     // mission.yaml
};

SafetyReadinessGateLevel derive_safety_gate_level(
  const SafetyFieldGateInputs & inputs) noexcept;

struct OleiHealthDecision
{
  std::array<bool, kOleiSensorCount> ready{};
  bool all_ready{false};
  bool fault_latched{false};
};

// Validates the independently published receive-runtime health for all three
// OLEI units. Both DDS receipt and the kernel-source stamp use local steady
// leases; a health heartbeat cannot renew an old scan.
class OleiHealthInbox final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  OleiHealthInbox(
    const tjy_forklift_sensors::SensorConfiguration & sensors,
    std::chrono::nanoseconds timeout);

  bool observe(
    SensorIndex sensor,
    const tjy_forklift_interfaces::msg::OleiSensorHealth & message,
    const builtin_interfaces::msg::Time & ros_now,
    TimePoint received_at) noexcept;
  OleiHealthDecision evaluate(TimePoint now) noexcept;

private:
  struct ExpectedIdentity
  {
    std::string name;
    std::string frame_id;
    std::string device_ip;
    std::string destination_ip;
    std::uint16_t destination_port{};
  };

  struct Channel
  {
    ExpectedIdentity expected;
    std::optional<tjy_forklift_interfaces::msg::OleiSensorHealth> latest;
    std::optional<TimePoint> received_at;
    std::optional<TimePoint> source_at;
    std::optional<TimePoint> last_observed_at;
    bool fault_latched{false};
  };

  static std::size_t index_of(SensorIndex sensor) noexcept;
  static bool same_health(
    const tjy_forklift_interfaces::msg::OleiSensorHealth & left,
    const tjy_forklift_interfaces::msg::OleiSensorHealth & right) noexcept;
  void latch_fault(std::size_t index) noexcept;

  std::array<Channel, kOleiSensorCount> channels_;
  std::chrono::nanoseconds timeout_{};
  std::optional<TimePoint> last_evaluation_time_;
};

struct SafetyReadinessEvidence
{
  std::array<bool, kOleiSensorCount> transformed_scan_fresh{};
  std::array<bool, kOleiSensorCount> receive_health_ready{};
  bool swept_envelope_valid{false};
  bool safety_context_fresh{false};
  bool safety_context_fault_free{false};
  bool stationary_feedback_fresh{false};
  bool stationary_feedback_fault_free{false};
  bool gate_runtime_fault_free{false};
  std::uint64_t safety_gate_revision{};
  std::optional<NearFieldGuard::TimePoint> last_gate_publication;
};

struct SafetyReadinessReport
{
  SafetyReadinessGateLevel gate_level{SafetyReadinessGateLevel::kOfflineAccepted};
  SafetyReadinessRuntimeState runtime_state{SafetyReadinessRuntimeState::kUnknown};
  bool healthy{false};
  bool hold_heartbeat_confirmed{false};
  bool feedback_fresh{false};
  std::uint64_t evidence_revision{};
};

// Produces the authoritative safety readiness heartbeat. An obstacle hold is
// healthy when the complete evidence chain is valid; health describes the
// safety mechanism, not whether its current decision permits motion.
class SafetyReadinessPublicationGate final
{
public:
  SafetyReadinessReport compose(
    SafetyReadinessGateLevel gate_level,
    SafetyReadinessRuntimeState runtime_state,
    const SafetyReadinessEvidence & evidence,
    NearFieldGuard::TimePoint now,
    std::chrono::nanoseconds gate_publication_timeout) noexcept;

  void latch_fault() noexcept;

private:
  static bool same_semantics(
    const SafetyReadinessReport & left,
    const SafetyReadinessReport & right) noexcept;
  void advance_revision() noexcept;

  std::optional<SafetyReadinessReport> previous_;
  std::optional<NearFieldGuard::TimePoint> last_now_;
  std::uint64_t revision_{};
  bool fault_latched_{false};
};

}  // namespace tjy_forklift_safety

#endif  // TJY_FORKLIFT_SAFETY__SAFETY_READINESS_HPP_
