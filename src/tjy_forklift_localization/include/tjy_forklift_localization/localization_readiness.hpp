#ifndef TJY_FORKLIFT_LOCALIZATION__LOCALIZATION_READINESS_HPP_
#define TJY_FORKLIFT_LOCALIZATION__LOCALIZATION_READINESS_HPP_

#include <cstdint>
#include <optional>

#include "tjy_forklift_localization/localization_runtime_evidence.hpp"

namespace tjy_forklift_localization
{

enum class LocalizationReadinessGateLevel : std::uint8_t
{
  kMissing = 0U,
  kOfflineAccepted = 1U,
  kFieldAccepted = 2U,
};

enum class LocalizationReadinessRuntimeState : std::uint8_t
{
  kUnknown = 0U,
  kUnconfigured = 1U,
  kInactive = 2U,
  kActive = 3U,
  kFault = 4U,
};

// Field acceptance is deliberately conjunctive across the three authoritative
// YAML files. A single edited enable or acceptance bit cannot promote the
// localization module to FIELD_ACCEPTED.
struct LocalizationFieldGateInputs
{
  bool localization_field_acceptance_accepted{false};  // mission.yaml
  bool authoritative_topology_accepted{false};         // mission.yaml
  bool c32_driver_accepted{false};                      // sensors.yaml
  bool c32_projection_accepted{false};                  // sensors.yaml
  bool h30_runtime_accepted{false};                     // sensors.yaml
  bool sole_owner_accepted{false};                      // vehicle.yaml
};

LocalizationReadinessGateLevel derive_localization_gate_level(
  const LocalizationFieldGateInputs & inputs) noexcept;

struct LocalizationReadinessReport
{
  LocalizationReadinessGateLevel gate_level{
    LocalizationReadinessGateLevel::kOfflineAccepted};
  LocalizationReadinessRuntimeState runtime_state{
    LocalizationReadinessRuntimeState::kUnknown};
  bool healthy{false};
  bool hold_heartbeat_confirmed{false};
  bool feedback_fresh{false};
  std::uint64_t evidence_revision{};
  std::uint64_t source_evidence_revision{};
};

// Converts the aggregate evidence into the sole authoritative localization
// readiness report. The publication revision advances on semantic changes;
// identical heartbeats retain the same revision and refresh the receiver's
// local steady-clock lease without inventing new evidence.
class LocalizationReadinessPublicationGate final
{
public:
  LocalizationReadinessReport compose(
    LocalizationReadinessGateLevel gate_level,
    LocalizationReadinessRuntimeState runtime_state,
    const LocalizationRuntimeEvidenceSnapshot & evidence) noexcept;

private:
  static bool same_semantics(
    const LocalizationReadinessReport & left,
    const LocalizationReadinessReport & right) noexcept;

  std::optional<LocalizationReadinessReport> previous_;
  std::uint64_t revision_{};
};

}  // namespace tjy_forklift_localization

#endif  // TJY_FORKLIFT_LOCALIZATION__LOCALIZATION_READINESS_HPP_
