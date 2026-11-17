#ifndef TJY_FORKLIFT_HARDWARE__PARKING_SCHEDULER_HPP_
#define TJY_FORKLIFT_HARDWARE__PARKING_SCHEDULER_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>

#include "tjy_forklift_hardware/protocol.hpp"

namespace tjy_forklift_hardware
{

using SchedulerTime = std::chrono::steady_clock::time_point;

enum class CanBusRole {kSteering, kDriveLift};

struct ParkingScheduleConfig
{
  std::chrono::nanoseconds frame_gap{};
  std::chrono::nanoseconds steering_period{};
  std::chrono::nanoseconds drive_lift_period{};
  std::int32_t steering_hold_raw{};
};

struct ScheduledCanFrame
{
  std::uint64_t token{};
  CanBusRole bus{CanBusRole::kDriveLift};
  CanFrame frame;
  SchedulerTime not_before;
  SchedulerTime issued_at;
  std::uint64_t group_sequence{};
  std::uint8_t frame_index{};
};

class ParkingHeartbeatScheduler final
{
public:
  ParkingHeartbeatScheduler(ParkingScheduleConfig config, SchedulerTime start);

  std::optional<ScheduledCanFrame> take_due(SchedulerTime now) noexcept;
  // Motion on one physical bus must not suppress the parking heartbeat on the
  // other. The sole owner uses this restricted form while a reviewed nonzero
  // group exclusively owns one bus.
  std::optional<ScheduledCanFrame> take_due_for_bus(
    CanBusRole bus, SchedulerTime now) noexcept;
  // Used once on a motion-to-hold transition. It restarts the selected stop
  // group at its first frame immediately; normal periodic calls must not use
  // this or they could starve the later frames of the group.
  bool force_group_due(CanBusRole bus, SchedulerTime now) noexcept;
  bool acknowledge_sent(std::uint64_t token, SchedulerTime sent_at) noexcept;
  // A transport failure aborts the incomplete group and schedules a fresh
  // parking group after that bus's admitted heartbeat period. The caller must
  // also report the failure to HardwareHealthSupervisor; this scheduler owns
  // cadence, not the persistent safety latch.
  bool acknowledge_failed(std::uint64_t token, SchedulerTime failed_at) noexcept;
  bool has_pending() const noexcept;
  bool group_in_progress(CanBusRole bus) const noexcept;
  bool internal_fault_latched() const noexcept;
  void set_steering_hold_raw(std::int32_t raw);
  // Cold-start bootstrap. The steering controller only emits 0x18F while the
  // 1 M bus carries the 080# keepalive (vehicle-verified 2026-10-27: 591
  // keepalives -> 591 telemetry frames, 1:1). Until the first measured angle
  // arrives, the steering stream therefore degenerates to that single
  // keepalive frame at the steering heartbeat period; the H0 target group
  // (which must never carry a guessed angle) resumes once bootstrap clears.
  void set_steering_bootstrap(bool active) noexcept;

private:
  struct StreamState
  {
    SchedulerTime due;
    SchedulerTime group_started_at;
    std::uint64_t group_sequence{};
    std::uint8_t frame_index{};
    // 首帧发出时固化本组帧数。18F到达只影响下一组，不能在待确认期间
    // 把H0两帧组变成单帧bootstrap组，或把单帧组扩成两帧。
    std::uint8_t frame_count{};
  };

  std::optional<ScheduledCanFrame> issue(
    CanBusRole bus, SchedulerTime now) noexcept;

  ParkingScheduleConfig config_;
  std::array<CanFrame, 3> drive_lift_frames_;
  std::array<CanFrame, 2> steering_frames_;
  StreamState drive_lift_;
  StreamState steering_;
  std::uint64_t next_token_{1U};
  std::optional<SchedulerTime> last_time_;
  bool internal_fault_latched_{false};
  bool steering_bootstrap_{false};
  std::optional<ScheduledCanFrame> pending_;
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__PARKING_SCHEDULER_HPP_
