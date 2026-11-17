#ifndef TJY_FORKLIFT_HARDWARE__COMMAND_ARBITER_HPP_
#define TJY_FORKLIFT_HARDWARE__COMMAND_ARBITER_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <variant>

namespace tjy_forklift_hardware
{

using MonotonicTime = std::chrono::steady_clock::time_point;

enum class ControlAuthority {kNone, kNavigation, kDocking, kForkHeight};
enum class IntentSource {kNavigation, kDocking, kForkHeight};

struct ParkIntent {};
struct BaseMotionIntent {double linear_x_mps{}; double angular_z_rad_s{};};
struct SteeringPreparationIntent {double target_angle_rad{};};
struct DockingPivotIntent {double target_angle_rad{}; double angular_z_rad_s{};};
struct ForkHeightIntent {double target_height_m{}; double tolerance_m{};};

using IntentPayload = std::variant<
  ParkIntent, BaseMotionIntent, SteeringPreparationIntent, DockingPivotIntent,
  ForkHeightIntent>;

struct IntentEnvelope
{
  IntentSource source{IntentSource::kNavigation};
  std::uint64_t authority_epoch{};
  std::uint64_t sequence{};
  IntentPayload payload{ParkIntent{}};
};

struct ArbiterConfig
{
  std::chrono::nanoseconds intent_timeout{};
};

struct GateSnapshot
{
  bool dual_owner_ready{false};
  // True means the safety decision is both fresh and currently permits motion.
  bool safety_permit_fresh{false};
  bool stationary_feedback_fresh{false};
  bool stationary{false};
  std::uint32_t hard_hold_mask{};
  std::uint64_t gate_sequence{};
  // H0转向控制器不依赖H2清障、吸合和四路反馈总门禁。该许可只能由
  // 唯一owner按双链路、公共安全门禁及发送健康状态计算，普通意图不能设置。
  bool steering_preparation_permitted{false};
};

enum class SubmitResult
{
  kAccepted,
  kIdempotent,
  kRejectedNoAuthority,
  kRejectedEpoch,
  kRejectedSource,
  kRejectedPayload,
  kRejectedReplay,
  kRejectedConflict,
  kRejectedTimeRegression,
};

enum class DecisionKind
{
  kPark,
  kBaseMotion,
  kSteeringPreparation,
  kDockingPivot,
  kForkHeight,
};

enum class DecisionBlocker : std::uint32_t
{
  kNone = 0U,
  kOwnerNotReady = 1U << 0U,
  kHardHold = 1U << 1U,
  kSafetyPermitStale = 1U << 2U,
  kConflictLatched = 1U << 3U,
  kNoAuthority = 1U << 4U,
  kAuthorityHandoff = 1U << 5U,
  kNoFreshIntent = 1U << 6U,
  kStationaryRequired = 1U << 7U,
  kExplicitPark = 1U << 8U,
  kGateTransition = 1U << 9U,
  kInternalFault = 1U << 10U,
};

struct ArbitrationDecision
{
  DecisionKind kind{DecisionKind::kPark};
  DecisionBlocker blocker{DecisionBlocker::kNoAuthority};
  ControlAuthority authority{ControlAuthority::kNone};
  std::uint64_t authority_epoch{};
  std::uint64_t sequence{};
  IntentPayload payload{ParkIntent{}};
};

class CommandArbiter final
{
public:
  explicit CommandArbiter(ArbiterConfig config);

  bool set_authority(ControlAuthority authority, std::uint64_t epoch) noexcept;
  SubmitResult submit(const IntentEnvelope & intent, MonotonicTime received_at) noexcept;
  ArbitrationDecision evaluate(const GateSnapshot & gates, MonotonicTime now) noexcept;
  // 运行保持只丢弃当前意图，不改变权限epoch和防重放高水位。
  void discard_active_intent() noexcept;

  bool conflict_latched() const noexcept;
  bool internal_fault_latched() const noexcept;
  ControlAuthority authority() const noexcept;
  std::uint64_t authority_epoch() const noexcept;

private:
  struct SourceRecord
  {
    bool present{false};
    std::uint64_t sequence{};
    IntentPayload payload{ParkIntent{}};
  };

  struct ActiveIntent
  {
    IntentEnvelope envelope;
    MonotonicTime received_at;
  };

  ArbiterConfig config_;
  ControlAuthority authority_{ControlAuthority::kNone};
  std::uint64_t authority_epoch_{};
  bool handoff_pending_{false};
  bool conflict_latched_{false};
  bool internal_fault_latched_{false};
  std::optional<MonotonicTime> last_time_;
  std::optional<std::uint64_t> last_gate_sequence_;
  std::array<SourceRecord, 3> source_records_{};
  std::optional<ActiveIntent> active_intent_;
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__COMMAND_ARBITER_HPP_
