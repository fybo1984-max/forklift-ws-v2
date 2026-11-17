#include "tjy_forklift_bringup/keyboard_teleop_runner.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <fcntl.h>
#include <limits>
#include <optional>
#include <thread>
#include <unistd.h>
#include <termios.h>

#include "tjy_forklift_bringup/keyboard_teleop_core.hpp"
#include "tjy_forklift_hardware/command_arbiter.hpp"
#include "tjy_forklift_hardware/hardware_runtime_config.hpp"
#include "tjy_forklift_hardware/protocol.hpp"

namespace tjy_forklift_bringup
{
namespace
{

namespace hw = tjy_forklift_hardware;
using Clock = std::chrono::steady_clock;
constexpr double kPi = 3.14159265358979323846;
constexpr std::uint32_t kTractionFeedbackBit = 1U << 0U;

class TerminalRawMode final
{
public:
  TerminalRawMode()
  {
    if (::isatty(STDIN_FILENO) == 0 || ::tcgetattr(STDIN_FILENO, &saved_) != 0) {
      return;
    }
    auto raw = saved_;
    raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;
    const int flags = ::fcntl(STDIN_FILENO, F_GETFL, 0);
    if (flags < 0 || ::tcsetattr(STDIN_FILENO, TCSANOW, &raw) != 0 ||
      ::fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK) != 0)
    {
      static_cast<void>(::tcsetattr(STDIN_FILENO, TCSANOW, &saved_));
      return;
    }
    saved_flags_ = flags;
    active_ = true;
  }

  ~TerminalRawMode()
  {
    if (active_) {
      static_cast<void>(::tcsetattr(STDIN_FILENO, TCSANOW, &saved_));
      static_cast<void>(::fcntl(STDIN_FILENO, F_SETFL, saved_flags_));
    }
  }

  bool active() const noexcept {return active_;}

private:
  termios saved_{};
  int saved_flags_{};
  bool active_{false};
};

struct Observation
{
  std::optional<hw::TractionFeedback> traction;
  std::optional<hw::SteeringFeedback> steering;
  std::optional<hw::ForkHeightFeedback> fork_height;
  std::optional<hw::ControllerFaultFeedback> controller_fault;
  hw::HealthDecision health;
  bool feedback_monitoring_armed{false};
  bool session_fault{false};
  bool monitor_fault{false};
};

Observation observe(const hw::CanOwnerRuntimeCycle & cycle, Observation previous)
{
  previous.monitor_fault = previous.monitor_fault || cycle.monitor_fault_latched ||
    cycle.authority_epoch_fault_latched;
  if (!cycle.owner.session.has_value()) {
    return previous;
  }
  const auto & session = *cycle.owner.session;
  previous.traction = session.feedback.traction;
  previous.steering = session.feedback.steering;
  previous.fork_height = session.feedback.fork_height;
  previous.controller_fault = session.feedback.controller_fault;
  previous.health = session.owner.health;
  previous.feedback_monitoring_armed = cycle.owner.feedback_monitoring_armed;
  previous.session_fault = previous.session_fault || session.session_fault_latched;
  return previous;
}

bool complete_feedback_ready(const Observation & value) noexcept
{
  return value.feedback_monitoring_armed && value.traction.has_value() &&
         value.steering.has_value() && value.fork_height.has_value() &&
         value.controller_fault.has_value() && value.controller_fault->code == 0U &&
         value.health.persistent_reasons == 0U &&
         value.health.transient_reasons == 0U &&
         value.health.persistent_stale_feedback_mask == 0U &&
         value.health.transient_stale_feedback_mask == 0U &&
         !value.session_fault && !value.monitor_fault;
}

bool traction_fresh(const Observation & value) noexcept
{
  return value.traction.has_value() &&
         (value.health.transient_stale_feedback_mask & kTractionFeedbackBit) == 0U &&
         (value.health.persistent_stale_feedback_mask & kTractionFeedbackBit) == 0U;
}

void update_gates(
  hw::CanOwnerRuntime & owner, const Observation & value,
  std::uint64_t & revision, bool & previous_fresh, bool & previous_stationary)
{
  const bool fresh = traction_fresh(value);
  const bool stationary = fresh && value.traction->rpm == 0;
  if (fresh != previous_fresh || stationary != previous_stationary) {
    ++revision;
    previous_fresh = fresh;
    previous_stationary = stationary;
  }
  // 人工挪车不启动OLEI/Nav2。现场人员与急停提供人工运动许可；CAN链路、
  // 完整反馈、发送失败和BUS-OFF仍由同一Owner独立保持PARK。
  owner.update_external_gates({true, true, fresh, stationary, 0U, revision});
}

bool accepted_submit(hw::SubmitResult result) noexcept
{
  return result == hw::SubmitResult::kAccepted ||
         result == hw::SubmitResult::kIdempotent;
}

hw::IntentPayload payload_for(const KeyboardCommand & command)
{
  switch (command.kind) {
    case KeyboardCommandKind::kBaseMotion:
      return hw::BaseMotionIntent{command.linear_x_mps, command.angular_z_rad_s};
    case KeyboardCommandKind::kSteeringPreparation:
      return hw::SteeringPreparationIntent{command.steering_target_rad};
    case KeyboardCommandKind::kPark:
    default:
      return hw::ParkIntent{};
  }
}

}  // namespace

int run_keyboard_teleop(
  const tjy_forklift_config::RuntimeConfiguration & runtime,
  const std::function<hw::CanOwnerRuntimeOpenResult(
    const hw::HardwareRuntimeConfig &)> & opener,
  const std::function<bool()> & stop_requested,
  std::ostream & output,
  std::ostream & error)
{
  if (!opener || !stop_requested) {
    error << "键盘遥控缺少Owner opener或停止条件\n";
    return 2;
  }
  TerminalRawMode terminal;
  if (!terminal.active()) {
    error << "键盘遥控必须从可交互终端启动\n";
    return 2;
  }

  const auto & vehicle = runtime.vehicle;
  const auto hardware = hw::make_hardware_runtime_config(
    vehicle, hw::CanOwnerOperatingMode::kProduction);
  auto opened = opener(hardware);
  if (!opened.ready()) {
    error << "键盘遥控Owner未打开: " << opened.detail << '\n';
    return 2;
  }
  auto owner = std::move(opened.runtime);
  const auto intent_refresh = std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(vehicle.can.intent_timeout_s / 3.0));
  const auto deadman = std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(vehicle.can.intent_timeout_s * 4.0));
  KeyboardTeleopCore teleop({
      vehicle.motion.precision_speed_max_mps,
      vehicle.motion.effective_wheelbase_m,
      vehicle.motion.normal_steering_limit_deg * kPi / 180.0,
      deadman});

  output << "键盘遥控已启动，当前持续PARK并等待完整反馈\n"
         << "按住W前进，按住S后退；A/D每次改变约5度，C回中；空格或K停车；Q退出\n"
         << "速度=" << vehicle.motion.precision_speed_max_mps
         << " m/s；松开W/S约" << vehicle.can.intent_timeout_s * 4.0
         << "秒自动PARK\n";

  Observation observation;
  std::uint64_t gate_revision = 1U;
  bool previous_fresh = false;
  bool previous_stationary = false;
  std::uint64_t authority_epoch{};
  std::uint64_t sequence{};
  Clock::time_point next_publish_at{};
  bool publish_scheduled = false;
  bool ready_reported = false;
  bool fault_reported = false;
  bool transient_reported = false;

  while (!stop_requested() && !teleop.quit_requested()) {
    const auto cycle = owner->run_due_cycle();
    if (!cycle.owner.cycle_executed) {
      const auto now = Clock::now();
      const auto wake = cycle.owner.next_cycle_not_before;
      std::this_thread::sleep_until(wake > now ? wake : now + std::chrono::milliseconds(1));
      continue;
    }
    observation = observe(cycle, observation);
    update_gates(
      *owner, observation, gate_revision, previous_fresh, previous_stationary);
    const auto now = cycle.owner.observed_at;

    const bool persistent_fault = observation.session_fault || observation.monitor_fault ||
      observation.health.persistent_reasons != 0U ||
      observation.health.persistent_stale_feedback_mask != 0U;
    const bool transient_fault = observation.health.transient_reasons != 0U ||
      observation.health.transient_stale_feedback_mask != 0U;
    if (persistent_fault) {
      teleop.force_park();
      if (!fault_reported) {
        error << "Owner/CAN/反馈进入持续PARK，当前会话不再接受运动；按Q退出\n";
        fault_reported = true;
      }
    } else if (transient_fault && authority_epoch != 0U) {
      teleop.force_park();
      if (!transient_reported) {
        error << "反馈短时过期，已PARK；反馈恢复后重新按住W/S即可\n";
        transient_reported = true;
      }
    } else {
      transient_reported = false;
    }

    if (authority_epoch == 0U && !persistent_fault &&
      complete_feedback_ready(observation) && observation.traction->rpm == 0)
    {
      const auto authority = owner->authority_state();
      if (authority.persistence_fault_latched ||
        authority.epoch == std::numeric_limits<std::uint64_t>::max() ||
        !owner->set_authority(hw::ControlAuthority::kDocking, authority.epoch + 1U))
      {
        teleop.force_park();
        fault_reported = true;
        error << "Owner权限无法安全建立，保持PARK；按Q退出\n";
      } else {
        authority_epoch = authority.epoch + 1U;
        output << "完整反馈和零速已确认，可以按住W/S挪车\n";
        ready_reported = true;
      }
    }

    char keys[32];
    const auto count = ::read(STDIN_FILENO, keys, sizeof(keys));
    if (count > 0) {
      for (ssize_t index = 0; index < count; ++index) {
        const char key = keys[index];
        if (authority_epoch == 0U || fault_reported) {
          if (key == 'q' || key == 'Q') {
            static_cast<void>(teleop.handle_key(key, now));
          }
          continue;
        }
        if (teleop.handle_key(key, now)) {
          publish_scheduled = false;
        }
      }
    }

    if (authority_epoch != 0U && !fault_reported &&
      (!publish_scheduled || now >= next_publish_at))
    {
      if (sequence == std::numeric_limits<std::uint64_t>::max()) {
        teleop.force_park();
        fault_reported = true;
        static_cast<void>(owner->request_shutdown_hold());
        error << "键盘意图序列耗尽，保持PARK；按Q退出\n";
      } else {
        const auto command = teleop.command(now);
        hw::IntentEnvelope intent;
        intent.source = hw::IntentSource::kDocking;
        intent.authority_epoch = authority_epoch;
        intent.sequence = ++sequence;
        intent.payload = payload_for(command);
        if (!accepted_submit(owner->submit(intent))) {
          teleop.force_park();
          fault_reported = true;
          static_cast<void>(owner->request_shutdown_hold());
          error << "唯一Owner拒绝键盘意图，保持PARK；按Q退出\n";
        }
        next_publish_at = now + intent_refresh;
        publish_scheduled = true;
      }
    }
  }

  teleop.force_park();
  static_cast<void>(owner->request_shutdown_hold());
  const auto shutdown_until = Clock::now() +
    6 * hardware.owner_core.parking.drive_lift_period;
  while (Clock::now() < shutdown_until) {
    static_cast<void>(owner->run_due_cycle());
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  if (ready_reported) {
    output << "键盘遥控已PARK并关闭Owner，正在恢复双PCAN只听模式\n";
  }
  return fault_reported ? 1 : 0;
}

}  // namespace tjy_forklift_bringup
