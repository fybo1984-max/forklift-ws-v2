#ifndef TJY_FORKLIFT_DOCKING__STATION_PIVOT_CONTROLLER_HPP_
#define TJY_FORKLIFT_DOCKING__STATION_PIVOT_CONTROLLER_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_interfaces/msg/hardware_feedback.hpp"
#include "tjy_forklift_interfaces/msg/localization_quality.hpp"
#include "tjy_forklift_interfaces/msg/safety_gate.hpp"
#include "tjy_forklift_interfaces/msg/vehicle_intent.hpp"

namespace tjy_forklift_docking
{

struct StationPivotConfig
{
  std::string map_frame;
  double steering_endpoint_rad{};
  double steering_tolerance_rad{};
  double target_yaw_tolerance_rad{};
  double initial_axis_admission_m{};
  double maximum_axis_displacement_m{};
  double wheel_speed_mps{};
  double effective_wheelbase_m{};
  std::chrono::steady_clock::duration owner_timeout{};
  std::chrono::steady_clock::duration safety_timeout{};
  std::chrono::steady_clock::duration localization_timeout{};
  std::chrono::steady_clock::duration pose_timeout{};
};

StationPivotConfig make_station_pivot_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission);

struct StationPivotGoal
{
  std::uint64_t mission_epoch{};
  std::uint64_t action_token{};
  std::uint64_t owner_authority_epoch{};
  std::string station_id;
  // 旋转轴目标使用mission.yaml指定地图坐标系中的米；target_yaw_rad使用REP-103弧度。
  double axis_x_m{};
  double axis_y_m{};
  double target_yaw_rad{};
};

enum class StationPivotState
{
  kInactivePark,
  kAwaitingInputs,
  kSteeringToEndpoint,
  kPivoting,
  kParkingAtTarget,
  kRecentering,
  kOperationalHold,
  kAlignmentRetryRequired,
  kManualReviewHold,
  kSucceeded,
};

struct StationPivotSnapshot
{
  StationPivotState state{StationPivotState::kInactivePark};
  std::optional<tjy_forklift_interfaces::msg::VehicleIntent> intent;
  double yaw_error_rad{};
  double axis_displacement_m{};
  bool terminal{false};
  bool success{false};
  bool alignment_retry_required{false};
  bool process_should_exit{false};
  std::string detail{"lifecycle inactive"};
};

// 站点Pivot只处理“到达安全对齐点后，转到目标航向并回中舵轮”。它不导航、
// 不开CAN、不推断托盘接触，也不持有任务流程。唯一输出是带身份的SI意图。
class StationPivotController final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  explicit StationPivotController(StationPivotConfig config);

  bool set_lifecycle_active(bool active, TimePoint now) noexcept;
  bool start(const StationPivotGoal & goal, TimePoint now) noexcept;
  // 成功或“已停车且舵轮回中”的接触前重新对齐结果可释放当前目标；
  // 运行中、保持中或不同身份均不得借此清除物理动作事实。
  bool release_goal(
    std::uint64_t mission_epoch, std::uint64_t action_token,
    TimePoint now) noexcept;
  bool observe_owner_feedback(
    const tjy_forklift_interfaces::msg::HardwareFeedback & feedback,
    TimePoint received_at) noexcept;
  bool observe_safety_gate(
    const tjy_forklift_interfaces::msg::SafetyGate & gate,
    TimePoint received_at) noexcept;
  bool observe_localization(
    const tjy_forklift_interfaces::msg::LocalizationQuality & quality,
    TimePoint received_at) noexcept;
  bool observe_pose(
    const geometry_msgs::msg::PoseStamped & pose,
    TimePoint received_at) noexcept;
  StationPivotSnapshot tick(TimePoint now) noexcept;
  StationPivotSnapshot snapshot() const;

private:
  bool observe_time(TimePoint now) noexcept;
  bool inputs_fresh(TimePoint now) const noexcept;
  bool inputs_consistent() const noexcept;
  bool stationary() const noexcept;
  bool steering_at(double target_rad) const noexcept;
  bool update_pose_errors() noexcept;
  double pivot_center_drift_m() const noexcept;
  void lock_pivot_direction_from_yaw_error() noexcept;
  void enter_operational_hold(const char * detail) noexcept;
  void enter_manual_review(const char * detail) noexcept;
  void enter_alignment_retry(const char * detail) noexcept;
  bool publish_park() noexcept;
  bool publish_steering(double target_rad) noexcept;
  bool publish_pivot() noexcept;

  const StationPivotConfig config_;
  std::optional<StationPivotGoal> goal_;
  std::optional<tjy_forklift_interfaces::msg::HardwareFeedback> owner_;
  std::optional<tjy_forklift_interfaces::msg::SafetyGate> safety_;
  std::optional<tjy_forklift_interfaces::msg::LocalizationQuality> localization_;
  std::optional<geometry_msgs::msg::PoseStamped> pose_;
  std::optional<TimePoint> owner_at_;
  std::optional<TimePoint> safety_at_;
  std::optional<TimePoint> localization_at_;
  std::optional<TimePoint> pose_at_;
  std::optional<TimePoint> last_time_;
  StationPivotSnapshot snapshot_;
  double locked_steering_target_rad_{};
  double locked_yaw_rate_rad_s_{};
  std::optional<double> pivot_start_x_m_;
  std::optional<double> pivot_start_y_m_;
  std::uint64_t intent_sequence_{};
  std::uint64_t owner_revision_{};
  std::uint64_t safety_revision_{};
  std::uint64_t localization_revision_{};
  bool lifecycle_active_{false};
  bool motion_started_{false};
  bool alignment_retry_pending_{false};
};

const char * to_string(StationPivotState state) noexcept;

}  // namespace tjy_forklift_docking

#endif  // TJY_FORKLIFT_DOCKING__STATION_PIVOT_CONTROLLER_HPP_
