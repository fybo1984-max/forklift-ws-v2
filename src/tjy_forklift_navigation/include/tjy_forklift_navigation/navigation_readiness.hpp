#ifndef TJY_FORKLIFT_NAVIGATION__NAVIGATION_READINESS_HPP_
#define TJY_FORKLIFT_NAVIGATION__NAVIGATION_READINESS_HPP_

#include <cstdint>
#include <optional>

#include "tjy_forklift_navigation/navigation_runtime_evidence.hpp"

namespace tjy_forklift_navigation
{

enum class NavigationReadinessGateLevel : std::uint8_t
{
  kMissing = 0U,
  kOfflineAccepted = 1U,
  kFieldAccepted = 2U,
};

enum class NavigationReadinessRuntimeState : std::uint8_t
{
  kUnknown = 0U,
  kUnconfigured = 1U,
  kInactive = 2U,
  kActive = 3U,
  kFault = 4U,
};

struct NavigationFieldGateInputs
{
  // Both values come from mission.yaml. The module-specific acceptance bit
  // cannot promote a partial child topology to a production navigation gate.
  bool navigation_field_acceptance_accepted{false};
  bool authoritative_topology_accepted{false};
};

NavigationReadinessGateLevel derive_navigation_gate_level(
  const NavigationFieldGateInputs & inputs) noexcept;

struct NavigationReadinessReport
{
  NavigationReadinessGateLevel gate_level{
    NavigationReadinessGateLevel::kOfflineAccepted};
  NavigationReadinessRuntimeState runtime_state{
    NavigationReadinessRuntimeState::kUnknown};
  bool healthy{false};
  bool hold_heartbeat_confirmed{false};
  bool feedback_fresh{false};
  std::uint64_t evidence_revision{};
  std::uint64_t source_evidence_revision{};
};

// Only the complete aggregate can compose MODULE_NAVIGATION readiness. This
// gate does not grant authority: it reports exact graph/lifecycle/odometry
// evidence and keeps owner-only heartbeat/feedback claims false.
class NavigationReadinessPublicationGate final
{
public:
  NavigationReadinessReport compose(
    NavigationReadinessGateLevel gate_level,
    NavigationReadinessRuntimeState runtime_state,
    const NavigationRuntimeEvidenceSnapshot & evidence) noexcept;

private:
  static bool same_semantics(
    const NavigationReadinessReport & left,
    const NavigationReadinessReport & right) noexcept;

  std::optional<NavigationReadinessReport> previous_;
  std::uint64_t revision_{};
};

}  // namespace tjy_forklift_navigation

#endif  // TJY_FORKLIFT_NAVIGATION__NAVIGATION_READINESS_HPP_
