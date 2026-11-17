#include "tjy_forklift_docking/station_pivot_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_docking
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

bool positive(double value) noexcept
{
  return std::isfinite(value) && value > 0.0;
}

std::chrono::steady_clock::duration seconds(double value)
{
  if (!positive(value)) {
    throw std::invalid_argument("Pivot输入租约必须是正有限秒数");
  }
  return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(value));
}

double normalize_angle(double value) noexcept
{
  return std::remainder(value, 2.0 * kPi);
}

std::optional<double> planar_yaw(const geometry_msgs::msg::PoseStamped & pose) noexcept
{
  const auto & q = pose.pose.orientation;
  if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) ||
    !std::isfinite(q.w))
  {
    return std::nullopt;
  }
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (!std::isfinite(norm) || std::abs(norm - 1.0) > 1.0e-3) {
    return std::nullopt;
  }
  return std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

template<typename Duration>
bool fresh(
  const std::optional<StationPivotController::TimePoint> & stamp,
  StationPivotController::TimePoint now, Duration timeout) noexcept
{
  return stamp.has_value() && now >= *stamp && now - *stamp <= timeout;
}

bool same_safety_interlock(
  const tjy_forklift_interfaces::msg::SafetyGate & left,
  const tjy_forklift_interfaces::msg::SafetyGate & right) noexcept
{
  return left.motion_permitted == right.motion_permitted &&
         left.hard_hold_mask == right.hard_hold_mask &&
         left.gate_revision == right.gate_revision;
}

bool same_localization_state(
  const tjy_forklift_interfaces::msg::LocalizationQuality & left,
  const tjy_forklift_interfaces::msg::LocalizationQuality & right) noexcept
{
  return left.motion_permitted == right.motion_permitted &&
         left.issue_mask == right.issue_mask &&
         left.revision == right.revision;
}

}  // namespace

StationPivotConfig make_station_pivot_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission)
{
  StationPivotConfig output;
  output.map_frame = mission.frame_id;
  output.steering_endpoint_rad = vehicle.motion.docking_pivot_steering_deg * kPi / 180.0;
  output.steering_tolerance_rad = mission.acceptance.pickup_heading_limit_rad;
  output.target_yaw_tolerance_rad = mission.acceptance.placement_yaw_tolerance_rad;
  output.initial_axis_admission_m =
    mission.acceptance.pickup_initial_pivot_axis_admission_m;
  output.maximum_axis_displacement_m =
    mission.acceptance.pickup_correction_max_lateral_error_m;
  // 旧完整循环把Pivot车身角速度限制为0.20 rad/s；按有效轴距换算舵驱轮
  // 切向速度，约为1350牵引需求。2000只是Owner硬上限，不能当作Pivot
  // 日常指令，否则会放大轮胎侧滑和C32旋转扫描畸变。
  output.wheel_speed_mps = vehicle.motion.docking_pivot_yaw_rate_rad_s *
    vehicle.motion.effective_wheelbase_m;
  output.effective_wheelbase_m = vehicle.motion.effective_wheelbase_m;
  output.owner_timeout = seconds(std::min(
      vehicle.can.feedback_timeout_s.at(0), vehicle.can.feedback_timeout_s.at(1)));
  output.safety_timeout = seconds(vehicle.can.safety_gate_timeout_s);
  output.localization_timeout = seconds(mission.localization.tracked_pose_timeout_s);
  output.pose_timeout = output.localization_timeout;
  return output;
}

StationPivotController::StationPivotController(StationPivotConfig config)
: config_(config)
{
  if (config_.map_frame.empty() ||
    !positive(config_.steering_endpoint_rad) ||
    std::abs(config_.steering_endpoint_rad - kPi / 2.0) > 1.0e-9 ||
    !positive(config_.steering_tolerance_rad) ||
    config_.steering_tolerance_rad >= config_.target_yaw_tolerance_rad ||
    !positive(config_.target_yaw_tolerance_rad) ||
    !positive(config_.initial_axis_admission_m) ||
    !positive(config_.maximum_axis_displacement_m) ||
    config_.initial_axis_admission_m >= config_.maximum_axis_displacement_m ||
    !positive(config_.wheel_speed_mps) ||
    !positive(config_.effective_wheelbase_m) ||
    config_.owner_timeout <= Clock::duration::zero() ||
    config_.safety_timeout <= Clock::duration::zero() ||
    config_.localization_timeout <= Clock::duration::zero() ||
    config_.pose_timeout <= Clock::duration::zero())
  {
    throw std::invalid_argument("站点Pivot配置无效或相互矛盾");
  }
}

bool StationPivotController::set_lifecycle_active(bool active, TimePoint now) noexcept
{
  if (!observe_time(now)) {
    return false;
  }
  if (active == lifecycle_active_) {
    return true;
  }
  lifecycle_active_ = active;
  if (!active) {
    if (goal_.has_value() && motion_started_) {
      enter_operational_hold("生命周期关闭，任务保留并请求PARK");
    } else {
      snapshot_.state = StationPivotState::kInactivePark;
      snapshot_.detail = "生命周期未激活";
      static_cast<void>(publish_park());
    }
    return true;
  }
  if (!goal_.has_value()) {
    snapshot_.state = StationPivotState::kAwaitingInputs;
    snapshot_.detail = "等待Pivot任务";
  }
  return true;
}

bool StationPivotController::start(const StationPivotGoal & goal, TimePoint now) noexcept
{
  if (!observe_time(now) || !lifecycle_active_ || goal_.has_value() ||
    goal.mission_epoch == 0U || goal.action_token == 0U ||
    goal.owner_authority_epoch == 0U || goal.station_id.empty() ||
    !std::isfinite(goal.axis_x_m) || !std::isfinite(goal.axis_y_m) ||
    !std::isfinite(goal.target_yaw_rad))
  {
    return false;
  }
  goal_ = goal;
  motion_started_ = false;
  alignment_retry_pending_ = false;
  intent_sequence_ = 0U;
  locked_steering_target_rad_ = 0.0;
  locked_yaw_rate_rad_s_ = 0.0;
  pivot_start_x_m_.reset();
  pivot_start_y_m_.reset();
  snapshot_ = StationPivotSnapshot{};
  snapshot_.state = StationPivotState::kAwaitingInputs;
  snapshot_.detail = "等待新鲜owner、安全、定位和位姿输入";
  return true;
}

bool StationPivotController::release_goal(
  std::uint64_t mission_epoch, std::uint64_t action_token,
  TimePoint now) noexcept
{
  if (!observe_time(now) || !lifecycle_active_ || !goal_.has_value())
  {
    return false;
  }
  const bool succeeded = snapshot_.state == StationPivotState::kSucceeded &&
    snapshot_.terminal && snapshot_.success;
  const bool realign_ready =
    snapshot_.state == StationPivotState::kAlignmentRetryRequired &&
    snapshot_.terminal && snapshot_.alignment_retry_required && stationary() &&
    steering_at(0.0);
  if ((!succeeded && !realign_ready) || goal_->mission_epoch != mission_epoch ||
    goal_->action_token != action_token)
  {
    return false;
  }
  goal_.reset();
  motion_started_ = false;
  alignment_retry_pending_ = false;
  locked_steering_target_rad_ = 0.0;
  locked_yaw_rate_rad_s_ = 0.0;
  pivot_start_x_m_.reset();
  pivot_start_y_m_.reset();
  snapshot_ = StationPivotSnapshot{};
  snapshot_.state = StationPivotState::kAwaitingInputs;
  snapshot_.detail = "上一Pivot身份已释放，等待下一任务";
  return true;
}

bool StationPivotController::observe_owner_feedback(
  const tjy_forklift_interfaces::msg::HardwareFeedback & feedback,
  TimePoint received_at) noexcept
{
  if (!observe_time(received_at) || feedback.feedback_revision == 0U ||
    feedback.feedback_revision <= owner_revision_)
  {
    return false;
  }
  owner_revision_ = feedback.feedback_revision;
  owner_ = feedback;
  owner_at_ = received_at;
  return true;
}

bool StationPivotController::observe_safety_gate(
  const tjy_forklift_interfaces::msg::SafetyGate & gate,
  TimePoint received_at) noexcept
{
  if (!observe_time(received_at) || gate.gate_revision == 0U ||
    gate.gate_revision < safety_revision_) {
    return false;
  }
  if (gate.gate_revision == safety_revision_) {
    if (!safety_.has_value() || !same_safety_interlock(*safety_, gate)) {
      return false;
    }
    // gate_revision只描述运动许可/硬保持变化。RPM==0及其新鲜度是同版本
    // 实时遥测，车辆开始转动时必须更新并续租；同版本改变许可或保持仍拒绝。
    safety_ = gate;
    safety_at_ = received_at;
    return true;
  }
  safety_revision_ = gate.gate_revision;
  safety_ = gate;
  safety_at_ = received_at;
  return true;
}

bool StationPivotController::observe_localization(
  const tjy_forklift_interfaces::msg::LocalizationQuality & quality,
  TimePoint received_at) noexcept
{
  if (!observe_time(received_at) || quality.revision == 0U ||
    quality.revision < localization_revision_) {
    return false;
  }
  if (quality.revision == localization_revision_) {
    if (!localization_.has_value() ||
      !same_localization_state(*localization_, quality))
    {
      return false;
    }
    // 定位revision同样只在语义变化时增加；稳定定位的周期心跳需要续租。
    localization_at_ = received_at;
    return true;
  }
  localization_revision_ = quality.revision;
  localization_ = quality;
  localization_at_ = received_at;
  return true;
}

bool StationPivotController::observe_pose(
  const geometry_msgs::msg::PoseStamped & pose,
  TimePoint received_at) noexcept
{
  if (!observe_time(received_at) || pose.header.frame_id != config_.map_frame ||
    !std::isfinite(pose.pose.position.x) || !std::isfinite(pose.pose.position.y) ||
    !planar_yaw(pose).has_value())
  {
    return false;
  }
  pose_ = pose;
  pose_at_ = received_at;
  return true;
}

StationPivotSnapshot StationPivotController::tick(TimePoint now) noexcept
{
  snapshot_.intent.reset();
  if (!observe_time(now)) {
    enter_manual_review("steady时钟倒退，Pivot身份和输入时序不可再信任");
    static_cast<void>(publish_park());
    return snapshot_;
  }
  if (!goal_.has_value()) {
    snapshot_.state = lifecycle_active_ ?
      StationPivotState::kAwaitingInputs : StationPivotState::kInactivePark;
    snapshot_.detail = lifecycle_active_ ? "等待Pivot任务" : "生命周期未激活";
    static_cast<void>(publish_park());
    return snapshot_;
  }
  if (snapshot_.terminal || snapshot_.state == StationPivotState::kManualReviewHold) {
    static_cast<void>(publish_park());
    return snapshot_;
  }
  if (!lifecycle_active_) {
    enter_operational_hold("生命周期未激活，保持当前Pivot任务");
    static_cast<void>(publish_park());
    return snapshot_;
  }
  if (!inputs_fresh(now)) {
    enter_operational_hold("Pivot输入缺失或过期，等待恢复并持续PARK");
    static_cast<void>(publish_park());
    return snapshot_;
  }
  if (owner_->controller_fault_code != 0U ||
    owner_->persistent_health_reasons != 0U ||
    owner_->persistent_stale_feedback_mask != 0U)
  {
    enter_manual_review("owner报告持久故障或持久反馈过期");
    static_cast<void>(publish_park());
    return snapshot_;
  }
  if (owner_->transient_health_reasons != 0U ||
    owner_->transient_stale_feedback_mask != 0U ||
    !safety_->motion_permitted || !safety_->stationary_feedback_fresh ||
    safety_->hard_hold_mask != 0U || !localization_->motion_permitted)
  {
    enter_operational_hold("安全或定位暂时禁止运动，保持任务并持续PARK");
    static_cast<void>(publish_park());
    return snapshot_;
  }
  if ((owner_->traction_valid && !std::isfinite(owner_->traction_speed_mps)) ||
    (owner_->steering_valid && !std::isfinite(owner_->steering_angle_rad)))
  {
    // valid位与数值矛盾时不允许Pivot，但单帧数值异常不应成为
    // 永久人工锁。持续PARK并保留同一任务，下一帧有限反馈可自动恢复。
    enter_operational_hold("owner反馈数值暂时无效，等待有限轮速和舵角");
    static_cast<void>(publish_park());
    return snapshot_;
  }
  if (!inputs_consistent()) {
    enter_manual_review("owner、安全或定位反馈矛盾");
    static_cast<void>(publish_park());
    return snapshot_;
  }
  if (!update_pose_errors()) {
    enter_manual_review("map位姿无法形成有限Pivot误差");
    static_cast<void>(publish_park());
    return snapshot_;
  }

  if (!alignment_retry_pending_ && !motion_started_ &&
    snapshot_.axis_displacement_m > config_.initial_axis_admission_m)
  {
    enter_alignment_retry("旋转前未到核准轴心，返回安全对齐点");
    static_cast<void>(publish_park());
    return snapshot_;
  }
  if (!pivot_start_x_m_.has_value() || !pivot_start_y_m_.has_value()) {
    // 旧完整循环的15 cm限制测量“Pivot开始位置到当前位置”的轴心漂移，
    // 不是当前位置到理论站点轴心的绝对误差。理论轴心误差只用于上面的
    // 起步准入；混用两者会让一个核准的10 cm起点在正常侧滑后被误停。
    pivot_start_x_m_ = pose_->pose.position.x;
    pivot_start_y_m_ = pose_->pose.position.y;
  }
  if (!alignment_retry_pending_ && motion_started_ &&
    pivot_center_drift_m() > config_.maximum_axis_displacement_m)
  {
    enter_alignment_retry("旋转轴漂移超出托盘外纠偏包络，返回安全对齐点");
    static_cast<void>(publish_park());
    return snapshot_;
  }

  if (snapshot_.state == StationPivotState::kOperationalHold) {
    if (std::abs(snapshot_.yaw_error_rad) <= config_.target_yaw_tolerance_rad) {
      snapshot_.state = StationPivotState::kParkingAtTarget;
    } else if (!motion_started_) {
      // 首次健康周期前也可能进入hold；此时尚未产生牵引动作，旧方向可能仍为零。
      // 必须依据恢复时的map yaw重新锁定方向，防止跳过物理旋转或转离目标。
      lock_pivot_direction_from_yaw_error();
      snapshot_.state = StationPivotState::kSteeringToEndpoint;
    } else if (steering_at(locked_steering_target_rad_) && motion_started_) {
      snapshot_.state = StationPivotState::kPivoting;
    } else {
      snapshot_.state = StationPivotState::kSteeringToEndpoint;
    }
  }

  if (snapshot_.state == StationPivotState::kAwaitingInputs) {
    if (std::abs(snapshot_.yaw_error_rad) <= config_.target_yaw_tolerance_rad) {
      snapshot_.state = StationPivotState::kParkingAtTarget;
    } else {
      lock_pivot_direction_from_yaw_error();
      snapshot_.state = StationPivotState::kSteeringToEndpoint;
    }
  }

  switch (snapshot_.state) {
    case StationPivotState::kSteeringToEndpoint:
      if (!stationary()) {
        snapshot_.detail = "等待牵引反馈归零后打满舵轮";
        static_cast<void>(publish_park());
      } else if (steering_at(locked_steering_target_rad_)) {
        snapshot_.state = StationPivotState::kPivoting;
        snapshot_.detail = "舵轮到位，下一周期开始低速旋转";
        static_cast<void>(publish_park());
      } else {
        snapshot_.detail = "H0舵轮正在到达Pivot端点";
        static_cast<void>(publish_steering(locked_steering_target_rad_));
      }
      break;
    case StationPivotState::kPivoting:
      if (std::abs(snapshot_.yaw_error_rad) <= config_.target_yaw_tolerance_rad ||
        snapshot_.yaw_error_rad * locked_yaw_rate_rad_s_ <= 0.0)
      {
        snapshot_.state = StationPivotState::kParkingAtTarget;
        snapshot_.detail = "目标航向已到，先停止H2";
        static_cast<void>(publish_park());
      } else {
        motion_started_ = true;
        snapshot_.detail = "按当前定位yaw低速旋转";
        static_cast<void>(publish_pivot());
      }
      break;
    case StationPivotState::kParkingAtTarget:
      if (!stationary()) {
        snapshot_.detail = alignment_retry_pending_ ?
          "重新对齐前等待H2零速反馈" : "目标航向后等待H2零速反馈";
        static_cast<void>(publish_park());
      } else {
        snapshot_.state = StationPivotState::kRecentering;
        snapshot_.detail = alignment_retry_pending_ ?
          "车辆已停，回中舵轮后返回安全对齐点" : "车辆已停，开始回中舵轮";
        static_cast<void>(publish_steering(0.0));
      }
      break;
    case StationPivotState::kRecentering:
      if (!stationary()) {
        // PARK下发后，牵引反馈可能比控制意图晚一个总线周期归零。这里继续
        // 等待真实零速，不能把正常减速尾差升级成人工复核，也不能在车辆
        // 尚未停稳时继续改变舵角。
        snapshot_.detail = "回中前等待H2零速反馈";
        static_cast<void>(publish_park());
      } else if (steering_at(0.0)) {
        snapshot_.terminal = true;
        if (alignment_retry_pending_) {
          snapshot_.state = StationPivotState::kAlignmentRetryRequired;
          snapshot_.success = false;
          snapshot_.alignment_retry_required = true;
          snapshot_.detail = "车辆已停车且舵轮回中，返回Nav2安全对齐点";
        } else {
          snapshot_.state = StationPivotState::kSucceeded;
          snapshot_.success = true;
          snapshot_.detail = "Pivot完成，车辆停车且舵轮回中";
        }
        static_cast<void>(publish_park());
      } else {
        snapshot_.detail = "H0舵轮正在回中";
        static_cast<void>(publish_steering(0.0));
      }
      break;
    case StationPivotState::kOperationalHold:
    case StationPivotState::kAlignmentRetryRequired:
    case StationPivotState::kManualReviewHold:
    case StationPivotState::kSucceeded:
    case StationPivotState::kInactivePark:
    case StationPivotState::kAwaitingInputs:
    default:
      static_cast<void>(publish_park());
      break;
  }
  return snapshot_;
}

StationPivotSnapshot StationPivotController::snapshot() const
{
  return snapshot_;
}

bool StationPivotController::observe_time(TimePoint now) noexcept
{
  if (last_time_.has_value() && now < *last_time_) {
    return false;
  }
  last_time_ = now;
  return true;
}

bool StationPivotController::inputs_fresh(TimePoint now) const noexcept
{
  return owner_.has_value() && safety_.has_value() && localization_.has_value() &&
         pose_.has_value() && fresh(owner_at_, now, config_.owner_timeout) &&
         fresh(safety_at_, now, config_.safety_timeout) &&
         fresh(localization_at_, now, config_.localization_timeout) &&
         fresh(pose_at_, now, config_.pose_timeout);
}

bool StationPivotController::inputs_consistent() const noexcept
{
  using Feedback = tjy_forklift_interfaces::msg::HardwareFeedback;
  return goal_.has_value() && owner_->authority_ack_valid &&
         owner_->accepted_authority == Feedback::AUTHORITY_DOCKING &&
         owner_->accepted_authority_epoch == goal_->owner_authority_epoch &&
         owner_->traction_valid && owner_->steering_valid &&
         owner_->controller_fault_valid && owner_->controller_fault_code == 0U &&
         owner_->persistent_stale_feedback_mask == 0U &&
         owner_->persistent_health_reasons == 0U;
}

bool StationPivotController::stationary() const noexcept
{
  return owner_.has_value() && owner_->traction_valid && owner_->traction_speed_mps == 0.0;
}

bool StationPivotController::steering_at(double target_rad) const noexcept
{
  return owner_.has_value() && owner_->steering_valid &&
         std::isfinite(owner_->steering_angle_rad) &&
         std::abs(owner_->steering_angle_rad - target_rad) <=
         config_.steering_tolerance_rad;
}

bool StationPivotController::update_pose_errors() noexcept
{
  if (!goal_.has_value() || !pose_.has_value()) {
    return false;
  }
  const auto yaw = planar_yaw(*pose_);
  if (!yaw.has_value()) {
    return false;
  }
  const double dx = pose_->pose.position.x - goal_->axis_x_m;
  const double dy = pose_->pose.position.y - goal_->axis_y_m;
  snapshot_.axis_displacement_m = std::hypot(dx, dy);
  snapshot_.yaw_error_rad = normalize_angle(goal_->target_yaw_rad - *yaw);
  return std::isfinite(snapshot_.axis_displacement_m) &&
         std::isfinite(snapshot_.yaw_error_rad);
}

double StationPivotController::pivot_center_drift_m() const noexcept
{
  if (!pose_.has_value() || !pivot_start_x_m_.has_value() ||
    !pivot_start_y_m_.has_value())
  {
    return std::numeric_limits<double>::infinity();
  }
  return std::hypot(
    pose_->pose.position.x - *pivot_start_x_m_,
    pose_->pose.position.y - *pivot_start_y_m_);
}

void StationPivotController::lock_pivot_direction_from_yaw_error() noexcept
{
  // yaw误差是map坐标系中按REP-103归一化后的弧度值。
  const double sign = snapshot_.yaw_error_rad > 0.0 ? 1.0 : -1.0;
  locked_steering_target_rad_ = sign * config_.steering_endpoint_rad;
  locked_yaw_rate_rad_s_ = sign *
    config_.wheel_speed_mps / config_.effective_wheelbase_m;
}

void StationPivotController::enter_operational_hold(const char * detail) noexcept
{
  snapshot_.state = StationPivotState::kOperationalHold;
  snapshot_.detail = detail;
}

void StationPivotController::enter_manual_review(const char * detail) noexcept
{
  snapshot_.state = StationPivotState::kManualReviewHold;
  snapshot_.detail = detail;
  snapshot_.terminal = false;
  snapshot_.success = false;
}

void StationPivotController::enter_alignment_retry(const char * detail) noexcept
{
  alignment_retry_pending_ = true;
  snapshot_.state = StationPivotState::kParkingAtTarget;
  snapshot_.detail = detail;
  snapshot_.terminal = false;
  snapshot_.success = false;
  snapshot_.alignment_retry_required = false;
}

bool StationPivotController::publish_park() noexcept
{
  if (!goal_.has_value() || intent_sequence_ == std::numeric_limits<std::uint64_t>::max()) {
    return false;
  }
  auto intent = tjy_forklift_interfaces::msg::VehicleIntent{};
  intent.source = intent.SOURCE_DOCKING;
  intent.authority_epoch = goal_->owner_authority_epoch;
  intent.sequence = ++intent_sequence_;
  intent.kind = intent.KIND_PARK;
  snapshot_.intent = std::move(intent);
  return true;
}

bool StationPivotController::publish_steering(double target_rad) noexcept
{
  if (!goal_.has_value() || intent_sequence_ == std::numeric_limits<std::uint64_t>::max()) {
    enter_manual_review("Pivot意图序列耗尽");
    return false;
  }
  auto intent = tjy_forklift_interfaces::msg::VehicleIntent{};
  intent.source = intent.SOURCE_DOCKING;
  intent.authority_epoch = goal_->owner_authority_epoch;
  intent.sequence = ++intent_sequence_;
  intent.kind = intent.KIND_STEERING_PREPARATION;
  intent.steering_target_rad = target_rad;
  snapshot_.intent = std::move(intent);
  return true;
}

bool StationPivotController::publish_pivot() noexcept
{
  if (!goal_.has_value() || intent_sequence_ == std::numeric_limits<std::uint64_t>::max()) {
    enter_manual_review("Pivot意图序列耗尽");
    return false;
  }
  auto intent = tjy_forklift_interfaces::msg::VehicleIntent{};
  intent.source = intent.SOURCE_DOCKING;
  intent.authority_epoch = goal_->owner_authority_epoch;
  intent.sequence = ++intent_sequence_;
  intent.kind = intent.KIND_DOCKING_PIVOT;
  intent.angular_z_rad_s = locked_yaw_rate_rad_s_;
  intent.steering_target_rad = locked_steering_target_rad_;
  snapshot_.intent = std::move(intent);
  return true;
}

const char * to_string(StationPivotState state) noexcept
{
  switch (state) {
    case StationPivotState::kInactivePark: return "inactive_park";
    case StationPivotState::kAwaitingInputs: return "awaiting_inputs";
    case StationPivotState::kSteeringToEndpoint: return "steering_to_endpoint";
    case StationPivotState::kPivoting: return "pivoting";
    case StationPivotState::kParkingAtTarget: return "parking_at_target";
    case StationPivotState::kRecentering: return "recentering";
    case StationPivotState::kOperationalHold: return "operational_hold";
    case StationPivotState::kAlignmentRetryRequired: return "alignment_retry_required";
    case StationPivotState::kManualReviewHold: return "manual_review_hold";
    case StationPivotState::kSucceeded: return "succeeded";
  }
  return "unknown";
}

}  // namespace tjy_forklift_docking
