#ifndef TJY_FORKLIFT_HARDWARE__HEALTH_SUPERVISOR_HPP_
#define TJY_FORKLIFT_HARDWARE__HEALTH_SUPERVISOR_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "tjy_forklift_hardware/parking_scheduler.hpp"

namespace tjy_forklift_hardware
{

using HealthTime = std::chrono::steady_clock::time_point;

enum class CanLinkState {kErrorActive, kErrorWarning, kErrorPassive, kBusOff, kStopped, kUnknown};
enum class FeedbackChannel : std::uint8_t {kTraction = 0U, kSteering = 1U, kForkHeight = 2U, kControllerFault = 3U};

struct LinkCounters
{
  std::uint64_t bus_error{};
  std::uint64_t bus_off{};
  std::uint64_t restarts{};
};

struct LinkSnapshot
{
  CanBusRole bus{CanBusRole::kDriveLift};
  CanLinkState state{CanLinkState::kUnknown};
  LinkCounters counters;
};

struct BusHealthCounters
{
  bool baseline_established{false};
  LinkCounters baseline;
  LinkCounters current;
  LinkCounters delta;
};

struct HealthConfig
{
  std::uint32_t required_feedback_mask{};
  std::array<std::chrono::nanoseconds, 4> feedback_timeouts{};
};

enum HealthReason : std::uint32_t
{
  kHealthNone = 0U,
  kDriveBusOff = 1U << 0U,
  kSteeringBusOff = 1U << 1U,
  kDriveRestart = 1U << 2U,
  kSteeringRestart = 1U << 3U,
  kDriveSendFailure = 1U << 4U,
  kSteeringSendFailure = 1U << 5U,
  // Transient until a recovery coordinator explicitly reports failure.
  kFeedbackStale = 1U << 6U,
  kHealthInternalFault = 1U << 7U,
  kFeedbackNotArmed = 1U << 8U,
  kLinkNotReady = 1U << 9U,
  kControllerFaultActive = 1U << 10U,
};

struct HealthDecision
{
  bool safe_hold{true};
  bool process_should_exit{false};
  std::uint32_t persistent_reasons{};
  std::uint32_t transient_reasons{};
  std::uint32_t transient_stale_feedback_mask{};
  std::uint32_t persistent_stale_feedback_mask{};
  // Every asserted or cleared gate component increments this revision. The
  // arbiter must include it in its gate sequence so a short hold cannot replay
  // an intent that predates the event.
  std::uint64_t gate_revision{};
  // Index 0 is drive/lift (H2); index 1 is steering (H0).
  std::array<BusHealthCounters, 2> bus_counters{};
};

class HardwareHealthSupervisor final
{
public:
  explicit HardwareHealthSupervisor(HealthConfig config);

  // All calls use one steady-clock domain and are serialized by the future sole
  // CAN owner. This pure logic class never opens CAN or terminates the owner.
  bool observe_link(const LinkSnapshot & snapshot, HealthTime now) noexcept;
  bool observe_feedback(FeedbackChannel channel, HealthTime now) noexcept;
  bool record_send_result(CanBusRole bus, bool success, HealthTime now) noexcept;
  bool report_controller_fault(std::uint16_t code, HealthTime now) noexcept;
  bool arm_feedback_monitoring(HealthTime now) noexcept;
  bool report_feedback_recovery_failed(
    std::uint32_t channel_mask, HealthTime now) noexcept;
  HealthDecision evaluate(HealthTime now) noexcept;

  bool feedback_armed() const noexcept;
  std::uint32_t persistent_reasons() const noexcept;
  std::uint64_t gate_revision() const noexcept;

private:
  struct LinkRecord
  {
    bool present{false};
    CanLinkState state{CanLinkState::kUnknown};
    BusHealthCounters counters;
  };

  bool accept_time(HealthTime now) noexcept;
  bool feedback_is_fresh(std::size_t index, HealthTime now) const noexcept;
  void latch_persistent(std::uint32_t reasons) noexcept;
  void note_gate_transition() noexcept;
  void refresh_feedback_staleness(HealthTime now) noexcept;

  HealthConfig config_;
  std::array<LinkRecord, 2> links_{};
  std::array<std::optional<HealthTime>, 4> feedback_times_{};
  std::array<bool, 4> feedback_stale_{};
  std::optional<HealthTime> last_time_;
  bool feedback_armed_{false};
  std::uint32_t persistent_reasons_{};
  std::uint32_t persistent_stale_feedback_mask_{};
  std::uint64_t gate_revision_{};
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__HEALTH_SUPERVISOR_HPP_
