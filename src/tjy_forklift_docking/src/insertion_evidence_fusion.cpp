#include "tjy_forklift_docking/insertion_evidence_fusion.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <iterator>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_docking
{
namespace
{

using Duration = std::chrono::steady_clock::duration;
using Goal = tjy_forklift_interfaces::action::PrecisionDock::Goal;
using Feedback = tjy_forklift_interfaces::msg::HardwareFeedback;

Duration seconds(double value)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("insertion evidence timeout must be positive and finite");
  }
  return std::chrono::duration_cast<Duration>(std::chrono::duration<double>(value));
}

std::int64_t stamp_ns(const builtin_interfaces::msg::Time & stamp) noexcept
{
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U ||
    (stamp.sec == 0 && stamp.nanosec == 0U))
  {
    return 0;
  }
  return static_cast<std::int64_t>(stamp.sec) * 1000000000LL +
         static_cast<std::int64_t>(stamp.nanosec);
}

std::optional<double> yaw_from_quaternion(const geometry_msgs::msg::Quaternion & value) noexcept
{
  if (!std::isfinite(value.x) || !std::isfinite(value.y) ||
    !std::isfinite(value.z) || !std::isfinite(value.w))
  {
    return std::nullopt;
  }
  const double norm = value.x * value.x + value.y * value.y +
    value.z * value.z + value.w * value.w;
  if (!std::isfinite(norm) || std::abs(norm - 1.0) > 1.0e-3) {
    return std::nullopt;
  }
  return std::atan2(
    2.0 * (value.w * value.z + value.x * value.y),
    1.0 - 2.0 * (value.y * value.y + value.z * value.z));
}

double normalize_angle(double value) noexcept
{
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kTwoPi = 2.0 * kPi;
  while (value > kPi) {
    value -= kTwoPi;
  }
  while (value < -kPi) {
    value += kTwoPi;
  }
  return value;
}

bool healthy_owner_feedback(
  const Feedback & feedback, std::uint64_t authority_epoch) noexcept
{
  return feedback.authority_ack_valid &&
         feedback.accepted_authority == Feedback::AUTHORITY_DOCKING &&
         feedback.accepted_authority_epoch == authority_epoch &&
         feedback.traction_valid && std::isfinite(feedback.traction_speed_mps) &&
         feedback.steering_valid && std::isfinite(feedback.steering_angle_rad) &&
         feedback.controller_fault_valid && feedback.controller_fault_code == 0U &&
         feedback.drive_lift_link_state == Feedback::LINK_ERROR_ACTIVE &&
         feedback.steering_link_state == Feedback::LINK_ERROR_ACTIVE &&
         feedback.persistent_health_reasons == 0U &&
         feedback.transient_health_reasons == 0U &&
         feedback.transient_stale_feedback_mask == 0U &&
         feedback.persistent_stale_feedback_mask == 0U;
}

}  // namespace

InsertionEvidenceConfig make_insertion_evidence_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission,
  const tjy_forklift_sensors::SensorConfiguration & sensors)
{
  const auto & insertion = mission.docking_runtime.insertion_evidence;
  return {
    mission.docking_runtime.enabled && insertion.enabled &&
      sensors.d435i.precision_docking_enabled,
    sensors.d435i.precision_observation.expected_frame_id,
    mission.localization.odom_frame,
    vehicle.base_frame,
    seconds(sensors.d435i.precision_observation.source_timeout_s),
    seconds(vehicle.can.feedback_timeout_s.at(0)),
    seconds(mission.localization.tracked_pose_timeout_s),
    vehicle.geometry.nominal_insertion_depth_m,
    insertion.consistency_tolerance_m,
    insertion.reverse_tolerance_m,
    insertion.visual_handoff_depth_m,
    insertion.irreversible_depth_m,
    mission.acceptance.pickup_heading_limit_rad,
    sensors.d435i.precision_observation.desired_face_longitudinal_m.value(),
    sensors.d435i.precision_observation.desired_face_lateral_m.value(),
    sensors.d435i.precision_observation.desired_face_yaw_rad.value(),
    vehicle.fork.pickup_and_dropoff_height_m,
    vehicle.fork.pickup_dropoff_tolerance_m,
    vehicle.geometry.fork_tip_x_m,
    static_cast<std::size_t>(std::ceil(
        (mission.localization.tracked_pose_timeout_s + vehicle.can.feedback_timeout_s.at(0)) /
        vehicle.can.frame_gap_s)) + 2U};
}

InsertionEvidenceFusion::InsertionEvidenceFusion(InsertionEvidenceConfig config)
: config_(std::move(config))
{
  if (config_.geometry_frame.empty() || config_.geometry_frame.front() == '/' ||
    config_.odom_frame.empty() || config_.odom_frame.front() == '/' ||
    config_.base_frame.empty() || config_.base_frame.front() == '/' ||
    config_.geometry_timeout <= Duration::zero() ||
    config_.traction_timeout <= Duration::zero() ||
    config_.odometry_timeout <= Duration::zero() ||
    config_.traction_history_capacity < 2U ||
    !std::isfinite(config_.nominal_depth_m) || config_.nominal_depth_m <= 0.0 ||
    !std::isfinite(config_.consistency_tolerance_m) ||
    config_.consistency_tolerance_m <= 0.0 ||
    config_.consistency_tolerance_m >= config_.nominal_depth_m ||
    !std::isfinite(config_.reverse_tolerance_m) || config_.reverse_tolerance_m <= 0.0 ||
    !std::isfinite(config_.visual_handoff_depth_m) ||
    config_.visual_handoff_depth_m <= config_.irreversible_depth_m ||
    config_.visual_handoff_depth_m >= config_.nominal_depth_m ||
    !std::isfinite(config_.irreversible_depth_m) ||
    config_.irreversible_depth_m <= config_.reverse_tolerance_m ||
    config_.irreversible_depth_m >= config_.nominal_depth_m ||
    !std::isfinite(config_.heading_tolerance_rad) || config_.heading_tolerance_rad <= 0.0)
  {
    throw std::invalid_argument("insertion evidence configuration is invalid");
  }
  if (!std::isfinite(config_.desired_face_x_m) ||
    !std::isfinite(config_.fork_tip_x_m) ||
    config_.fork_tip_x_m < config_.desired_face_x_m ||
    !std::isfinite(config_.desired_face_y_m) ||
    !std::isfinite(config_.desired_face_yaw_rad) ||
    !std::isfinite(config_.drop_height_m) ||
    !std::isfinite(config_.drop_height_tolerance_m) ||
    config_.drop_height_tolerance_m <= 0.0)
  {
    throw std::invalid_argument("insertion target/drop geometry must be finite and bounded");
  }
  snapshot_.state = config_.enabled ? InsertionEvidenceState::kInactive :
    InsertionEvidenceState::kDisabled;
  snapshot_.detail = config_.enabled ? "lifecycle inactive" :
    "triple insertion evidence disabled by authoritative YAML gates";
}

bool InsertionEvidenceFusion::set_lifecycle_active(bool active, TimePoint now) noexcept
{
  if (!accept_time(now) || snapshot_.state == InsertionEvidenceState::kFault ||
    snapshot_.state == InsertionEvidenceState::kManualReviewHold)
  {
    return false;
  }
  if (!config_.enabled) {
    lifecycle_active_ = false;
    snapshot_.state = InsertionEvidenceState::kDisabled;
    return false;
  }
  if (!active) {
    carried_target_.reset();
    lifecycle_active_ = false;
    if (goal_.has_value() && snapshot_.irreversible_region_entered) {
      enter_manual_review("lifecycle ended during an irreversible fork-travel phase");
    } else {
      snapshot_.state = InsertionEvidenceState::kInactive;
      snapshot_.task_preserved = goal_.has_value();
      snapshot_.transfer_status.reset();
      snapshot_.detail = goal_.has_value() ?
        "lifecycle inactive; insertion task preserved in PARK" : "lifecycle inactive";
    }
    return true;
  }
  lifecycle_active_ = true;
  snapshot_.state = goal_.has_value() ? InsertionEvidenceState::kAwaitingSources :
    InsertionEvidenceState::kAwaitingGoal;
  snapshot_.detail = goal_.has_value() ? "awaiting fresh fork-travel evidence" :
    "awaiting token-bound insert/withdraw goal";
  return true;
}

bool InsertionEvidenceFusion::bind_goal(
  const Goal & goal, std::uint64_t owner_authority_epoch,
  bool withdraw_baseline_confirmed, TimePoint now) noexcept
{
  if (!accept_time(now) || !lifecycle_active_ || goal_.has_value() ||
    goal.mission_epoch == 0U || goal.action_token == 0U ||
    owner_authority_epoch == 0U ||
    !((goal.station_id == "station_1" && goal.maneuver == Goal::MANEUVER_INSERT) ||
    ((goal.station_id == "station_2" || goal.station_id == "station_3") &&
    goal.maneuver == Goal::MANEUVER_WITHDRAW)) ||
    goal.target_pose.header.frame_id.empty() ||
    (goal.maneuver == Goal::MANEUVER_WITHDRAW && !withdraw_baseline_confirmed) ||
    (goal.maneuver != Goal::MANEUVER_WITHDRAW && withdraw_baseline_confirmed))
  {
    return false;
  }
  goal_ = goal;
  owner_authority_epoch_ = owner_authority_epoch;
  clear_goal_samples();
  withdraw_baseline_confirmed_ = withdraw_baseline_confirmed;
  if (withdraw_active() && carried_target_.has_value() &&
    goal.mission_epoch >= carried_target_->mission_epoch &&
    goal.mission_epoch - carried_target_->mission_epoch <= 1U &&
    carried_target_->insertion_token < goal.action_token)
  {
    // Mission advances its epoch when pickup completes. The same carried
    // pallet belongs to that immediate dropoff, not to a later pickup cycle.
    // 前序降叉事实由唯一任务执行器确认。
    // 当前高度/静止及新动作Owner身份仍必须重新取得，不能复用运输前的测量租约。
    initial_face_ = carried_target_->face;
    target_travel_m_ = initial_face_->x - config_.desired_face_x_m;
    withdraw_seeded_ = true;
  }
  carried_target_.reset();
  goal_bound_at_ = now;
  // 抽叉一经派发就已经处于载货/已插入事实之后；任何证据中断都不能退回可重试分支。
  snapshot_.irreversible_region_entered = withdraw_active();
  snapshot_.state = InsertionEvidenceState::kAwaitingSources;
  snapshot_.task_preserved = true;
  snapshot_.detail = withdraw_active() ?
    "withdraw goal bound; awaiting loaded baseline and three reverse-distance sources" :
    "insert goal bound; awaiting post-bind D435i, owner and control-Odometry baselines";
  return true;
}

bool InsertionEvidenceFusion::release_goal(
  std::uint64_t mission_epoch, std::uint64_t action_token, TimePoint now) noexcept
{
  if (!accept_time(now) || !goal_.has_value() ||
    !exact_identity(mission_epoch, action_token) ||
    (snapshot_.irreversible_region_entered && snapshot_.state != InsertionEvidenceState::kComplete))
  {
    return false;
  }
  if (!withdraw_active() && snapshot_.state == InsertionEvidenceState::kComplete &&
    initial_face_.has_value() && latest_odometry_.has_value())
  {
    // 完成距离之后仍可能有制动位移；只能在新鲜零轮速下保存最终相对几何。
    if (!inputs_fresh(now) || !evidence_consistent() || !last_traction_speed_mps_.has_value() ||
      *last_traction_speed_mps_ != 0.0) {return false;}
    carried_target_ = CarriedTarget{goal_->mission_epoch, goal_->action_token, transformed_face()};
  }
  goal_.reset();
  owner_authority_epoch_ = 0U;
  clear_goal_samples();
  snapshot_.state = lifecycle_active_ ? InsertionEvidenceState::kAwaitingGoal :
    InsertionEvidenceState::kInactive;
  snapshot_.task_preserved = false;
  snapshot_.detail = "insertion evidence identity released";
  return true;
}

bool InsertionEvidenceFusion::observe_geometry(
  const tjy_forklift_interfaces::msg::BoundPrecisionGeometry & geometry,
  TimePoint received_at) noexcept
{
  if (!accept_time(received_at) || !lifecycle_active_ || !goal_.has_value() ||
    snapshot_.state == InsertionEvidenceState::kManualReviewHold ||
    snapshot_.state == InsertionEvidenceState::kFault ||
    snapshot_.state == InsertionEvidenceState::kComplete)
  {
    return false;
  }
  if (!exact_identity(geometry.mission_epoch, geometry.action_token)) {
    enter_manual_review("D435i evidence identity contradicts the active insertion token");
    return false;
  }
  if (withdraw_seeded_) {
    const auto source = stamp_ns(geometry.header.stamp);
    if (!geometry.valid || source <= last_geometry_stamp_ns_ ||
      geometry.binding_revision <= last_geometry_revision_) {
      return false;
    }
    if (geometry.header.frame_id != config_.geometry_frame ||
      !std::isfinite(geometry.longitudinal_error_m) ||
      !std::isfinite(geometry.lateral_error_m) ||
      !std::isfinite(geometry.heading_error_rad)) {
      enter_manual_review("returning withdrawal vision has malformed geometry");
      return false;
    }
    // 几何尚无当前里程计时，不把车体系中的旧运输几何与新观测直接比较。
    if (!latest_odometry_.has_value()) {return false;}
    if (traction_history_.empty() || source > traction_history_.back().stamp_ns) {
      // Camera and CAN callbacks can arrive in either order. Keep one camera
      // sample until measured wheel history covers its source time. Comparing
      // it with the delayed pose would create a false geometry contradiction.
      if ((!pending_returning_geometry_.has_value() ||
        source > stamp_ns(pending_returning_geometry_->header.stamp)) &&
        (traction_history_.empty() || source - traction_history_.back().stamp_ns <=
        std::chrono::duration_cast<std::chrono::nanoseconds>(config_.geometry_timeout).count()))
      {
        pending_returning_geometry_ = geometry;
      }
      return false;
    }
    // The retained face and returning camera fit are independent measurements.
    // Compare their angular intervals using both configured error budgets.
    // Initial pickup acceptance and odometry drift retain their single limits.
    const auto expected = transformed_face(source);
    if (std::hypot(geometry.longitudinal_error_m + config_.desired_face_x_m - expected.x,
      geometry.lateral_error_m + config_.desired_face_y_m - expected.y) >
      config_.consistency_tolerance_m ||
      std::abs(normalize_angle(geometry.heading_error_rad + config_.desired_face_yaw_rad -
      expected.theta)) >= 2.0 * config_.heading_tolerance_rad)
    {
      enter_manual_review("returning withdrawal vision contradicts the retained pallet geometry");
      return false;
    }
    last_geometry_stamp_ns_ = source;
    last_geometry_revision_ = geometry.binding_revision;
    return true;
  }
  // 旧工程实车循环在约30 cm后会被货叉遮住托盘面。完成视觉交接后，D435i
  // 不再是继续插入的证据源；此时只核对动作身份，丢弃遮挡产生的无效/旧帧。
  if (visual_handoff_locked_) {
    evaluate(received_at);
    return snapshot_.state != InsertionEvidenceState::kOperationalHold &&
           snapshot_.state != InsertionEvidenceState::kManualReviewHold;
  }
  const auto source_stamp = stamp_ns(geometry.header.stamp);
  if (source_stamp > 0 && source_stamp <= last_geometry_stamp_ns_) {
    // ROS队列中的旧帧不是物理矛盾。丢弃它，不续租；tick()仍会在真正超时后PARK。
    return false;
  }
  if (!geometry.valid || geometry.header.frame_id != config_.geometry_frame ||
    source_stamp <= 0 ||
    geometry.binding_revision == 0U ||
    geometry.binding_revision <= last_geometry_revision_ ||
    !std::isfinite(geometry.longitudinal_error_m) ||
    !std::isfinite(geometry.lateral_error_m) || !std::isfinite(geometry.heading_error_rad))
  {
    enter_uncertain("D435i insertion evidence is invalid, stale or replayed");
    return false;
  }
  last_geometry_stamp_ns_ = source_stamp;
  last_geometry_revision_ = geometry.binding_revision;
  geometry_received_at_ = received_at;
  // 旧工程完整实车循环证明约30 cm后托盘面会被遮挡。交接点之前仍要求
  // 三路一致；交接点锁定后不再把遮挡后的视觉噪声解释成反向插叉。
  if (!initial_geometry_longitudinal_m_.has_value()) {
    initial_geometry_longitudinal_m_ = geometry.longitudinal_error_m;
    geometry_msgs::msg::Pose2D face;
    face.x = geometry.longitudinal_error_m + config_.desired_face_x_m;
    face.y = geometry.lateral_error_m + config_.desired_face_y_m;
    face.theta = normalize_angle(geometry.heading_error_rad + config_.desired_face_yaw_rad);
    initial_face_ = face;
    // Insert to the physical fork-tip depth, including the measured initial
    // gap. Seeded withdrawal already uses the saved measured carried face.
    // A withdrawal without that attachment retains the full configured travel.
    if (!withdraw_active()) {
      target_travel_m_ = config_.fork_tip_x_m + config_.nominal_depth_m - face.x;
      if (!std::isfinite(target_travel_m_) || target_travel_m_ <= 0.0) {
        enter_manual_review("initial pallet face cannot define a positive insertion travel");
        return false;
      }
    }
    snapshot_.vision_progress_m = 0.0;
  } else {
    const double progress = directed_progress(
      geometry.longitudinal_error_m - *initial_geometry_longitudinal_m_);
    if (!note_progress(snapshot_.vision_progress_m, progress, "D435i")) {
      return false;
    }
    snapshot_.vision_progress_m = progress;
  }
  evaluate(received_at);
  return snapshot_.state != InsertionEvidenceState::kOperationalHold &&
         snapshot_.state != InsertionEvidenceState::kManualReviewHold;
}

bool InsertionEvidenceFusion::observe_owner_feedback(
  const Feedback & feedback, TimePoint received_at) noexcept
{
  if (!accept_time(received_at) || !lifecycle_active_ || !goal_.has_value() ||
    snapshot_.state == InsertionEvidenceState::kManualReviewHold ||
    snapshot_.state == InsertionEvidenceState::kFault)
  {
    return false;
  }
  if (feedback.accepted_authority_epoch != owner_authority_epoch_ ||
    feedback.accepted_authority != Feedback::AUTHORITY_DOCKING)
  {
    enter_manual_review("owner authority identity contradicts the active insertion token");
    return false;
  }
  if (feedback.feedback_revision > 0U &&
    feedback.feedback_revision <= last_owner_feedback_revision_ &&
    feedback.health_revision < last_owner_health_revision_) {return false;}
  if (feedback.feedback_revision == 0U || feedback.health_revision == 0U ||
    feedback.health_revision < last_owner_health_revision_ ||
    !healthy_owner_feedback(feedback, owner_authority_epoch_))
  {
    traction_unavailable_ = true;
    last_owner_health_revision_ = std::max(last_owner_health_revision_, feedback.health_revision);
    enter_transient_hold("unique-owner traction evidence is temporarily unhealthy");
    return false;
  }
  if (feedback.feedback_revision > 0U &&
    feedback.feedback_revision <= last_owner_feedback_revision_)
  {
    // Owner旧帧只丢弃，绝不把同一动作升级为人工复核。
    return false;
  }
  if (withdraw_seeded_) {
    if (!feedback.fork_height_valid || !std::isfinite(feedback.fork_height_m) ||
      std::abs(feedback.fork_height_m - config_.drop_height_m) > config_.drop_height_tolerance_m)
    {
      if (fork_travel_observed()) {
        enter_manual_review("withdrawal fork height no longer confirms the lowered pallet");
      } else {
        enter_transient_hold("waiting for fresh drop height before occluded withdrawal");
      }
      return false;
    }
    if (!withdraw_stationary_confirmed_) {
      if (feedback.traction_speed_mps != 0.0) {
        enter_transient_hold("occluded withdrawal must establish its baseline while parked");
        return false;
      }
      withdraw_stationary_confirmed_ = true;
      visual_handoff_locked_ = true;
    }
  }
  latest_feedback_stamp_ = feedback.header.stamp;
  if (traction_received_at_.has_value()) {
    if (received_at - *traction_received_at_ >= config_.traction_timeout) {
      // 超时期间Owner已被上层命令为PARK，不能把未知时间段积分成位移。
      // 从这张新鲜帧重新续租，保留此前累计值；Odometry会独立暴露任何漏计位移。
      last_owner_feedback_revision_ = feedback.feedback_revision;
      last_owner_health_revision_ = feedback.health_revision;
      last_traction_speed_mps_ = feedback.traction_speed_mps;
      traction_received_at_ = received_at;
      traction_unavailable_ = true;
      enter_transient_hold("unique-owner traction evidence recovered after a lease gap");
      return false;
    }
    const double elapsed = std::chrono::duration<double>(
      received_at - *traction_received_at_).count();
    const double progress = snapshot_.traction_progress_m + directed_progress(
      -0.5 * (*last_traction_speed_mps_ + feedback.traction_speed_mps) * elapsed);
    if (!note_progress(snapshot_.traction_progress_m, progress, "owner traction")) {
      return false;
    }
    snapshot_.traction_progress_m = progress;
  } else {
    snapshot_.traction_progress_m = progress_offset_m_;
  }
  traction_unavailable_ = false;
  const auto sample_stamp = stamp_ns(feedback.header.stamp);
  if (sample_stamp > 0 &&
    (traction_history_.empty() || sample_stamp > traction_history_.back().stamp_ns))
  {
    traction_history_.push_back({sample_stamp, snapshot_.traction_progress_m});
    while (traction_history_.size() > config_.traction_history_capacity) {
      traction_history_.pop_front();
    }
  }
  last_owner_feedback_revision_ = feedback.feedback_revision;
  last_owner_health_revision_ = feedback.health_revision;
  last_traction_speed_mps_ = feedback.traction_speed_mps;
  traction_received_at_ = received_at;
  if (pending_returning_geometry_.has_value() && sample_stamp >=
    stamp_ns(pending_returning_geometry_->header.stamp))
  {
    const auto pending = std::exchange(pending_returning_geometry_, std::nullopt);
    if (sample_stamp - stamp_ns(pending->header.stamp) <
      std::chrono::duration_cast<std::chrono::nanoseconds>(config_.geometry_timeout).count())
    {
      static_cast<void>(observe_geometry(*pending, received_at));
    }
  }
  evaluate(received_at);
  return snapshot_.state != InsertionEvidenceState::kOperationalHold &&
         snapshot_.state != InsertionEvidenceState::kManualReviewHold;
}

bool InsertionEvidenceFusion::observe_control_odometry(
  const nav_msgs::msg::Odometry & odometry, TimePoint received_at) noexcept
{
  if (!accept_time(received_at) || !lifecycle_active_ || !goal_.has_value() ||
    snapshot_.state == InsertionEvidenceState::kManualReviewHold ||
    snapshot_.state == InsertionEvidenceState::kFault)
  {
    return false;
  }
  const auto source_stamp = stamp_ns(odometry.header.stamp);
  const auto yaw = yaw_from_quaternion(odometry.pose.pose.orientation);
  if (source_stamp > 0 && source_stamp <= last_odometry_stamp_ns_) {
    // TF/Odometry队列的旧样本不续租，也不破坏已经形成的动作证据。
    return false;
  }
  if (odometry.header.frame_id != config_.odom_frame ||
    odometry.child_frame_id != config_.base_frame || source_stamp <= 0 ||
    !yaw.has_value() ||
    !std::isfinite(odometry.pose.pose.position.x) ||
    !std::isfinite(odometry.pose.pose.position.y))
  {
    enter_uncertain("Cartographer control-Odometry evidence is invalid or replayed");
    return false;
  }
  last_odometry_stamp_ns_ = source_stamp;
  odometry_received_at_ = received_at;
  if (!initial_odom_x_m_.has_value()) {
    initial_odom_x_m_ = odometry.pose.pose.position.x;
    initial_odom_y_m_ = odometry.pose.pose.position.y;
    insertion_axis_yaw_rad_ = *yaw;
    snapshot_.odometry_progress_m = progress_offset_m_;
  } else {
    // odom坐标系可能相对map有固定旋转；初始Cartographer车身航向是目标map插入轴
    // 在odom中的等价方向。只取该轴的有符号投影，禁止用欧氏距离掩盖横移。
    const double dx = odometry.pose.pose.position.x - *initial_odom_x_m_;
    const double dy = odometry.pose.pose.position.y - *initial_odom_y_m_;
    const double progress = progress_offset_m_ + directed_progress(
      -(dx * std::cos(*insertion_axis_yaw_rad_) +
      dy * std::sin(*insertion_axis_yaw_rad_)));
    const double lateral = -dx * std::sin(*insertion_axis_yaw_rad_) +
      dy * std::cos(*insertion_axis_yaw_rad_);
    if (std::abs(lateral) > config_.consistency_tolerance_m ||
      std::abs(normalize_angle(*yaw - *insertion_axis_yaw_rad_)) >=
      config_.heading_tolerance_rad)
    {
      enter_uncertain("control-Odometry heading left the reviewed straight insertion axis");
      return false;
    }
    if (!note_progress(snapshot_.odometry_progress_m, progress, "control Odometry")) {
      return false;
    }
    snapshot_.odometry_progress_m = progress;
  }
  latest_odometry_ = odometry;
  evaluate(received_at);
  return snapshot_.state != InsertionEvidenceState::kOperationalHold &&
         snapshot_.state != InsertionEvidenceState::kManualReviewHold;
}

bool InsertionEvidenceFusion::observe_owner_physical(
  const tjy_forklift_interfaces::msg::DockingTransferStatus & physical,
  TimePoint received_at) noexcept
{
  if (!accept_time(received_at) || !lifecycle_active_ || !goal_.has_value() ||
    snapshot_.state == InsertionEvidenceState::kManualReviewHold ||
    snapshot_.state == InsertionEvidenceState::kFault)
  {
    return false;
  }
  if (!exact_identity(physical.mission_epoch, physical.action_token)) {
    enter_manual_review("owner physical identity contradicts the active insertion token");
    return false;
  }
  // 缺失样本不是物理矛盾；即使revision未变，也必须先撤销运动许可。
  // 不保存此帧或续租，恢复仍要等新的有效CAN revision。
  if (physical.source_unavailable && !physical.feedback_consistent &&
    !physical.lift_moving_known && !physical.fork_contact_known &&
    !physical.fork_inserted_known && !physical.target_height_reached_known)
  {
    physical_unavailable_ = true;
    enter_transient_hold("owner explicitly reports an unavailable physical sample");
    return false;
  }
  if (physical.feedback_revision > 0U &&
    physical.feedback_revision <= last_physical_revision_)
  {
    return false;
  }
  const bool common_invalid = physical.source_unavailable || physical.feedback_revision == 0U ||
    !physical.feedback_consistent || !physical.lift_moving_known || physical.lift_moving;
  const bool withdraw_fact_contradicted = withdraw_active() &&
    ((physical.fork_contact_known && !physical.fork_contact) ||
    (physical.fork_inserted_known && !physical.fork_inserted) ||
    (physical.target_height_reached_known && !physical.target_height_reached));
  const bool maneuver_invalid = withdraw_active() ?
    !withdraw_baseline_confirmed_ :
    (physical.fork_contact_known || physical.fork_inserted_known);
  if (withdraw_fact_contradicted) {
    // 父任务已经确认“插入完成、降叉完成”。与该物理事实矛盾不能通过等待
    // 新帧消除，必须保持PARK并由现场确认。
    enter_manual_review("withdraw baseline contradicts the completed insert/lower task facts");
    return false;
  }
  if (common_invalid || maneuver_invalid) {
    physical_unavailable_ = true;
    enter_uncertain(withdraw_active() ?
      "withdraw baseline is temporarily unavailable" :
      "owner physical source is stale/inconsistent or claimed unsupported insertion facts");
    return false;
  }
  physical_unavailable_ = false;
  last_physical_revision_ = physical.feedback_revision;
  owner_physical_ = physical;
  physical_received_at_ = received_at;
  evaluate(received_at);
  return snapshot_.state != InsertionEvidenceState::kOperationalHold &&
         snapshot_.state != InsertionEvidenceState::kManualReviewHold;
}

InsertionEvidenceSnapshot InsertionEvidenceFusion::tick(TimePoint now) noexcept
{
  if (!accept_time(now) || !goal_.has_value() ||
    snapshot_.state == InsertionEvidenceState::kManualReviewHold ||
    snapshot_.state == InsertionEvidenceState::kFault)
  {
    return snapshot_;
  }
  if (withdraw_active() && withdraw_source_deadline_missed(now)) {
    // 未运动时可重建同步基线；已有位移时必须保留累计值，PARK等待新鲜且一致的
    // 证据，不能借短时缺帧清零行程。恢复后的物理矛盾仍进入人工复核。
    if (!fork_travel_observed()) {
      reset_waiting_withdraw_baselines(now);
    }
    enter_transient_hold(
      "one or more required withdrawal evidence sources are missing or expired");
  } else if (evidence_ready() && !inputs_fresh(now)) {
    enter_transient_hold("one or more fork-travel evidence leases expired");
  } else {
    evaluate(now);
  }
  return snapshot_;
}

std::optional<double> InsertionEvidenceFusion::traction_progress_at(
  std::int64_t source_stamp_ns) const noexcept
{
  if (source_stamp_ns <= 0 || traction_history_.empty() ||
    source_stamp_ns > traction_history_.back().stamp_ns ||
    traction_history_.back().stamp_ns - source_stamp_ns >
    std::chrono::duration_cast<std::chrono::nanoseconds>(config_.odometry_timeout).count())
  {
    return std::nullopt;
  }
  if (source_stamp_ns <= traction_history_.front().stamp_ns) {
    // All fork-travel baselines are acquired while parked. Older pose stamps
    // at startup refer to that position. An evicted moving sample cannot be
    // replaced by the earliest retained distance.
    if (source_stamp_ns < traction_history_.front().stamp_ns &&
      traction_history_.front().progress_m != progress_offset_m_)
    {
      return std::nullopt;
    }
    return traction_history_.front().progress_m;
  }
  const auto after = std::lower_bound(
    traction_history_.begin(), traction_history_.end(), source_stamp_ns,
    [](const StampedTractionProgress & sample, std::int64_t stamp) {
      return sample.stamp_ns < stamp;
    });
  const auto before = std::prev(after);
  const double fraction = static_cast<double>(source_stamp_ns - before->stamp_ns) /
    static_cast<double>(after->stamp_ns - before->stamp_ns);
  return before->progress_m + fraction * (after->progress_m - before->progress_m);
}

geometry_msgs::msg::Pose2D InsertionEvidenceFusion::transformed_face(
  std::int64_t source_stamp_ns) const noexcept
{
  const auto & pose = latest_odometry_->pose.pose;
  const double axis = *insertion_axis_yaw_rad_;
  const double dx = pose.position.x - *initial_odom_x_m_;
  const double dy = pose.position.y - *initial_odom_y_m_;
  double x = initial_face_->x - (std::cos(axis) * dx + std::sin(axis) * dy);
  const auto pose_traction = traction_progress_at(last_odometry_stamp_ns_);
  const auto target_traction = source_stamp_ns > 0 ? traction_progress_at(source_stamp_ns) :
    std::optional<double>(snapshot_.traction_progress_m);
  if (pose_traction.has_value() && target_traction.has_value()) {
    // The straight-action axis is fixed. Measured wheel travel transports the
    // delayed pose to the requested sensor time, including braking intervals.
    x -= (withdraw_active() ? 1.0 : -1.0) * (*target_traction - *pose_traction);
  }
  const double y = initial_face_->y - (-std::sin(axis) * dx + std::cos(axis) * dy);
  const double relative_yaw = normalize_angle(*yaw_from_quaternion(pose.orientation) - axis);
  geometry_msgs::msg::Pose2D output;
  output.x = std::cos(relative_yaw) * x + std::sin(relative_yaw) * y;
  output.y = -std::sin(relative_yaw) * x + std::cos(relative_yaw) * y;
  output.theta = normalize_angle(initial_face_->theta - relative_yaw);
  return output;
}

std::optional<tjy_forklift_interfaces::msg::PalletTargetEvidence>
InsertionEvidenceFusion::pallet_target(TimePoint now) const noexcept
{
  if (!goal_.has_value() || !initial_face_.has_value() || !latest_odometry_.has_value() ||
    !visual_handoff_locked_ || !inputs_fresh(now) || !evidence_consistent() ||
    (snapshot_.state != InsertionEvidenceState::kTracking &&
    snapshot_.state != InsertionEvidenceState::kComplete))
  {
    return std::nullopt;
  }
  tjy_forklift_interfaces::msg::PalletTargetEvidence output;
  // 两个独立的源时间戳都保留；接线层不能用定时器时刻把旧位姿续租。
  output.header.frame_id = config_.base_frame;
  output.header.stamp = latest_feedback_stamp_;
  output.pose_source_stamp = latest_odometry_->header.stamp;
  output.mission_epoch = goal_->mission_epoch;
  output.action_token = goal_->action_token;
  output.maneuver = withdraw_active() ? output.WITHDRAW : output.INSERT;
  output.face = transformed_face();
  output.valid = true;
  return output;
}

std::optional<VerifiedInsertionPath> InsertionEvidenceFusion::completed_insertion_path(
  TimePoint now) const
{
  if (!goal_.has_value() || withdraw_active() ||
    snapshot_.state != InsertionEvidenceState::kComplete ||
    !inputs_fresh(now) || !evidence_consistent() ||
    !last_traction_speed_mps_.has_value() || *last_traction_speed_mps_ != 0.0 ||
    !initial_odom_x_m_.has_value() || !initial_odom_y_m_.has_value() ||
    !insertion_axis_yaw_rad_.has_value() || !latest_odometry_.has_value())
  {
    return std::nullopt;
  }
  const auto yaw = yaw_from_quaternion(latest_odometry_->pose.pose.orientation);
  if (!yaw.has_value()) {return std::nullopt;}
  VerifiedInsertionPath path;
  path.mission_epoch = goal_->mission_epoch;
  path.action_token = goal_->action_token;
  path.frame_id = config_.odom_frame;
  path.entry_pose.x = *initial_odom_x_m_;
  path.entry_pose.y = *initial_odom_y_m_;
  path.entry_pose.theta = *insertion_axis_yaw_rad_;
  path.inserted_pose.x = latest_odometry_->pose.pose.position.x;
  path.inserted_pose.y = latest_odometry_->pose.pose.position.y;
  path.inserted_pose.theta = *yaw;
  path.travel_target_m = target_travel_m_;
  return path;
}

bool InsertionEvidenceFusion::restore_carried_target(
  std::uint64_t mission_epoch, std::uint64_t insertion_token,
  const geometry_msgs::msg::Pose2D & face) noexcept
{
  if (!lifecycle_active_ || goal_.has_value() || carried_target_.has_value() ||
    snapshot_.state != InsertionEvidenceState::kAwaitingGoal ||
    mission_epoch == 0U || insertion_token == 0U ||
    !std::isfinite(face.x) || !std::isfinite(face.y) || !std::isfinite(face.theta) ||
    // Older snapshots measured a travel of nominal_depth_m from the outside
    // safety point. Accept that measured legacy face for unloading only.
    std::min(std::abs(face.x - config_.fork_tip_x_m - config_.nominal_depth_m),
      std::abs(face.x - config_.desired_face_x_m - config_.nominal_depth_m)) >
      config_.consistency_tolerance_m ||
    std::abs(face.y - config_.desired_face_y_m) > config_.consistency_tolerance_m ||
    // The final relative angle includes initial camera acceptance and the
    // independently bounded insertion-axis drift, each using the reviewed limit.
    std::abs(face.theta - config_.desired_face_yaw_rad) > 2.0 * config_.heading_tolerance_rad)
  {
    return false;
  }
  carried_target_ = CarriedTarget{mission_epoch, insertion_token, face};
  return true;
}

bool InsertionEvidenceFusion::restore_withdrawal_checkpoint(
  double completed_m, const geometry_msgs::msg::Pose2D & current_face) noexcept
{
  if (!withdraw_active() || !withdraw_seeded_ || !initial_face_.has_value() ||
    snapshot_.state != InsertionEvidenceState::kAwaitingSources ||
    progress_offset_m_ != 0.0 ||
    traction_received_at_.has_value() || odometry_received_at_.has_value() ||
    !std::isfinite(completed_m) || completed_m <= 0.0 ||
    completed_m >= target_travel_m_ ||
    !std::isfinite(current_face.x) || !std::isfinite(current_face.y) ||
    !std::isfinite(current_face.theta) ||
    std::hypot(current_face.x - (initial_face_->x - completed_m),
    current_face.y - initial_face_->y) > config_.consistency_tolerance_m ||
    std::abs(normalize_angle(current_face.theta - initial_face_->theta)) >=
    2.0 * config_.heading_tolerance_rad)
  {
    return false;
  }
  initial_face_ = current_face;
  progress_offset_m_ = completed_m;
  snapshot_.vision_progress_m = completed_m;
  snapshot_.traction_progress_m = completed_m;
  snapshot_.odometry_progress_m = completed_m;
  return true;
}

std::optional<geometry_msgs::msg::Pose2D> InsertionEvidenceFusion::carried_target_face() const noexcept
{
  if (!carried_target_.has_value()) {return std::nullopt;}
  return carried_target_->face;
}

std::optional<double> InsertionEvidenceFusion::remaining_travel_m(TimePoint now) const noexcept
{
  if (!goal_.has_value() || !inputs_fresh(now) ||
    (snapshot_.state != InsertionEvidenceState::kTracking &&
    snapshot_.state != InsertionEvidenceState::kComplete))
  {
    return std::nullopt;
  }
  return std::max(0.0, target_travel_m_ - std::max(
    snapshot_.traction_progress_m, snapshot_.odometry_progress_m));
}

InsertionEvidenceSnapshot InsertionEvidenceFusion::snapshot() const
{
  return snapshot_;
}

bool InsertionEvidenceFusion::accept_time(TimePoint now) noexcept
{
  if (last_time_.has_value() && now < *last_time_) {
    enter_fault("steady clock regressed");
    return false;
  }
  last_time_ = now;
  return true;
}

bool InsertionEvidenceFusion::exact_identity(
  std::uint64_t mission_epoch, std::uint64_t action_token) const noexcept
{
  return goal_.has_value() && mission_epoch == goal_->mission_epoch &&
         action_token == goal_->action_token;
}

bool InsertionEvidenceFusion::withdraw_active() const noexcept
{
  return goal_.has_value() && goal_->maneuver == Goal::MANEUVER_WITHDRAW;
}

bool InsertionEvidenceFusion::fork_travel_observed() const noexcept
{
  // 小于YAML反向容差的位移可能只是D435i、轮速积分或里程计零点抖动，
  // 不能据此把尚未实际抽叉的等待态升级成人工永久锁。
  return std::max({snapshot_.vision_progress_m, snapshot_.traction_progress_m,
           snapshot_.odometry_progress_m}) >= config_.reverse_tolerance_m;
}

double InsertionEvidenceFusion::directed_progress(
  double insertion_direction_progress) const noexcept
{
  return withdraw_active() ? -insertion_direction_progress : insertion_direction_progress;
}

bool InsertionEvidenceFusion::withdraw_source_deadline_missed(TimePoint now) const noexcept
{
  if (!withdraw_active() || !goal_bound_at_.has_value() || now < *goal_bound_at_) {
    return false;
  }
  const auto missed = [now, this](
    const std::optional<TimePoint> & received, Duration timeout) noexcept
    {
      return received.has_value() ?
        now < *received || now - *received >= timeout :
        now - *goal_bound_at_ >= timeout;
    };
  return (!withdraw_seeded_ && missed(geometry_received_at_, config_.geometry_timeout)) ||
         missed(traction_received_at_, config_.traction_timeout) ||
         missed(odometry_received_at_, config_.odometry_timeout) ||
         missed(physical_received_at_, config_.traction_timeout);
}

bool InsertionEvidenceFusion::inputs_fresh(TimePoint now) const noexcept
{
  const bool geometry_fresh = visual_handoff_locked_ ||
    (geometry_received_at_.has_value() && now >= *geometry_received_at_ &&
    now - *geometry_received_at_ < config_.geometry_timeout);
  return geometry_fresh && !physical_unavailable_ && !traction_unavailable_ &&
         traction_received_at_.has_value() &&
         odometry_received_at_.has_value() && physical_received_at_.has_value() &&
         now >= *traction_received_at_ && now - *traction_received_at_ < config_.traction_timeout &&
         now >= *odometry_received_at_ && now - *odometry_received_at_ < config_.odometry_timeout &&
         now >= *physical_received_at_ && now - *physical_received_at_ < config_.traction_timeout;
}

bool InsertionEvidenceFusion::evidence_ready() const noexcept
{
  return (initial_geometry_longitudinal_m_.has_value() ||
         (withdraw_seeded_ && withdraw_stationary_confirmed_)) && initial_odom_x_m_.has_value() &&
         last_traction_speed_mps_.has_value() && owner_physical_.has_value();
}

bool InsertionEvidenceFusion::evidence_consistent() const noexcept
{
  if (visual_handoff_locked_) {
    const double synchronized_traction = traction_progress_at(last_odometry_stamp_ns_)
      .value_or(snapshot_.traction_progress_m);
    return std::abs(synchronized_traction - snapshot_.odometry_progress_m) <=
           config_.consistency_tolerance_m;
  }
  // 相机、定位与轮速源时间不同。复用已限长的实测轮速历史，把各路行程
  // 平移到当前轮速时刻后比较，避免0.1 m/s下500 ms延迟被误判成5 cm偏差。
  // 无历史覆盖时保留原始比较；补偿不修改完成行程，也不扩大一致性门限。
  const std::array<double, 3> values{{
      progress_at_latest_traction(snapshot_.vision_progress_m, last_geometry_stamp_ns_),
      snapshot_.traction_progress_m,
      progress_at_latest_traction(snapshot_.odometry_progress_m, last_odometry_stamp_ns_)}};
  const auto limits = std::minmax_element(values.begin(), values.end());
  return *limits.second - *limits.first <= config_.consistency_tolerance_m;
}

double InsertionEvidenceFusion::progress_at_latest_traction(
  double progress_m, std::int64_t source_stamp_ns) const noexcept
{
  const double source_traction = traction_progress_at(source_stamp_ns)
    .value_or(snapshot_.traction_progress_m);
  return progress_m + snapshot_.traction_progress_m - source_traction;
}

bool InsertionEvidenceFusion::note_progress(
  double previous, double current, const char * source) noexcept
{
  if (!std::isfinite(current)) {
    enter_uncertain("insertion progress became non-finite");
    return false;
  }
  // Withdrawal specifies a minimum exit distance. Delayed pose confirmation
  // and braking can add outward travel, which increases pallet clearance.
  // Source agreement, reverse travel and near-field Safety still apply.
  if (!withdraw_active() && current > target_travel_m_ + config_.consistency_tolerance_m) {
    enter_uncertain("fork travel exceeded the nominal depth and consistency allowance");
    return false;
  }
  if (current < previous - config_.reverse_tolerance_m ||
    current < -config_.reverse_tolerance_m)
  {
    const std::string detail = std::string(source) +
      " evidence moved opposite to the active fork-travel direction";
    enter_uncertain(detail.c_str());
    return false;
  }
  return true;
}

void InsertionEvidenceFusion::evaluate(TimePoint now) noexcept
{
  if (!goal_.has_value() || snapshot_.state == InsertionEvidenceState::kManualReviewHold ||
    snapshot_.state == InsertionEvidenceState::kFault)
  {
    return;
  }
  const bool crossed_irreversible_boundary =
    std::max({snapshot_.vision_progress_m, snapshot_.traction_progress_m,
      snapshot_.odometry_progress_m}) >= config_.irreversible_depth_m;
  if (!snapshot_.irreversible_region_entered && crossed_irreversible_boundary) {
    // 任一绑定证据首次越过10 cm就必须先形成单调事实；即使同周期发现三源
    // 不一致或过期，该事实也必须先上送Mission，防止重启后盲目重放插叉。
    snapshot_.irreversible_region_entered = true;
    publish_irreversible_marker();
    if (snapshot_.state == InsertionEvidenceState::kFault) {
      return;
    }
  }
  if (!evidence_ready() || !inputs_fresh(now)) {
    snapshot_.state = InsertionEvidenceState::kAwaitingSources;
    if (!snapshot_.irreversible_region_entered) {
      snapshot_.transfer_status.reset();
    }
    snapshot_.task_preserved = true;
    snapshot_.detail = "awaiting fresh post-bind insertion evidence baselines";
    return;
  }
  if (!evidence_consistent()) {
    enter_uncertain("three insertion distances exceed the YAML consistency tolerance");
    return;
  }
  // 视觉遮挡交接使用同步后的定位行程，避免等待延迟位姿跨30 cm时
  // 相机已被托盘遮挡；最终插入完成仍要求未经补偿的各路实际行程到位。
  if (!visual_handoff_locked_ &&
    snapshot_.vision_progress_m >= config_.visual_handoff_depth_m &&
    snapshot_.traction_progress_m >= config_.visual_handoff_depth_m &&
    progress_at_latest_traction(snapshot_.odometry_progress_m, last_odometry_stamp_ns_) >=
    config_.visual_handoff_depth_m)
  {
    visual_handoff_locked_ = true;
  }
  const double minimum = visual_handoff_locked_ ?
    std::min(snapshot_.traction_progress_m, snapshot_.odometry_progress_m) :
    std::min({snapshot_.vision_progress_m,
      snapshot_.traction_progress_m, snapshot_.odometry_progress_m});
  // 只消除double相减在目标行程边界产生的机器舍入误差；不是现场容差，
  // 三源之间仍必须满足YAML的5 cm一致性门限。
  constexpr double kComparisonEpsilonM = 1.0e-9;
  const bool complete = snapshot_.state == InsertionEvidenceState::kComplete ||
    minimum + kComparisonEpsilonM >= target_travel_m_;
  publish_status(complete);
  snapshot_.state = complete ? InsertionEvidenceState::kComplete :
    InsertionEvidenceState::kTracking;
  snapshot_.task_preserved = !complete;
  snapshot_.detail = complete ?
    "D435i visual anchor plus owner wheel and control Odometry prove full fork travel" :
    (visual_handoff_locked_ ?
    "D435i visual handoff locked; owner wheel and control Odometry continue straight travel" :
    "three fresh insertion evidence sources agree; straight insertion may continue");
}

void InsertionEvidenceFusion::publish_irreversible_marker() noexcept
{
  if (!goal_.has_value() || output_revision_ == std::numeric_limits<std::uint64_t>::max()) {
    enter_fault("insertion irreversible marker revision exhausted");
    return;
  }
  tjy_forklift_interfaces::msg::DockingTransferStatus output;
  output.mission_epoch = goal_->mission_epoch;
  output.action_token = goal_->action_token;
  output.feedback_revision = ++output_revision_;
  output.insertion_irreversible_known = true;
  output.insertion_irreversible = true;
  // 这里只声明已经越过不可重放边界；接触、完全插入和升降仍保持unknown。
  // known子集来自当前token绑定证据，因此自身一致，但绝不据此继续运动。
  output.feedback_consistent = true;
  snapshot_.transfer_status = output;
}

void InsertionEvidenceFusion::publish_status(bool complete) noexcept
{
  if (!goal_.has_value() || !owner_physical_.has_value()) {
    return;
  }
  if (output_revision_ == std::numeric_limits<std::uint64_t>::max()) {
    enter_fault("insertion evidence output revision exhausted");
    return;
  }
  auto output = *owner_physical_;
  output.mission_epoch = goal_->mission_epoch;
  output.action_token = goal_->action_token;
  output.feedback_revision = ++output_revision_;
  output.insertion_irreversible_known = true;
  output.insertion_irreversible = snapshot_.irreversible_region_entered;
  if (withdraw_active()) {
    // 抽叉完成前保留父流程已验证的true/true；只有三源共同达到0.88 m才能清零。
    output.fork_contact_known = true;
    output.fork_contact = !complete;
    output.fork_inserted_known = true;
    output.fork_inserted = !complete;
    // 当前CAN协议没有接触/插入传感器，抽叉绑定也不会重复上一动作的高度结果。
    // 这里沿用同一任务执行器已持久确认的“已插入且降叉完成”父事实。
    output.target_height_reached_known = true;
    output.target_height_reached = true;
  } else {
    // 插入完成前unknown必须保持unknown，绝不把“尚无证据”伪装成false。
    output.fork_contact_known = complete;
    output.fork_contact = complete;
    output.fork_inserted_known = complete;
    output.fork_inserted = complete;
  }
  output.feedback_consistent = true;
  snapshot_.transfer_status = output;
}

void InsertionEvidenceFusion::enter_transient_hold(const char * detail) noexcept
{
  // 短时租约丢失只让当前动作PARK等待。token、三路零点、累计进度和不可重放
  // 事实全部保留；下一组新鲜且一致的帧会由evaluate()恢复同一动作，不重放插叉。
  if (!snapshot_.irreversible_region_entered) {
    snapshot_.transfer_status.reset();
  }
  snapshot_.state = InsertionEvidenceState::kOperationalHold;
  snapshot_.task_preserved = goal_.has_value();
  snapshot_.process_should_exit = false;
  snapshot_.detail = detail == nullptr ?
    "fork-travel evidence temporarily unavailable; waiting in PARK" : detail;
}

void InsertionEvidenceFusion::enter_uncertain(const char * detail) noexcept
{
  if (!snapshot_.irreversible_region_entered) {
    snapshot_.transfer_status.reset();
  }
  snapshot_.task_preserved = goal_.has_value();
  if (snapshot_.irreversible_region_entered &&
    (!withdraw_active() || fork_travel_observed()))
  {
    enter_manual_review(detail);
    return;
  }
  snapshot_.state = InsertionEvidenceState::kOperationalHold;
  snapshot_.detail = detail == nullptr ?
    "insertion evidence uncertain before irreversible boundary" : detail;
}

void InsertionEvidenceFusion::enter_manual_review(const char * detail) noexcept
{
  lifecycle_active_ = false;
  snapshot_.state = InsertionEvidenceState::kManualReviewHold;
  if (!snapshot_.irreversible_region_entered) {
    snapshot_.transfer_status.reset();
  }
  snapshot_.task_preserved = goal_.has_value();
  snapshot_.process_should_exit = false;
  snapshot_.detail = detail == nullptr ?
    "irreversible insertion evidence requires physical review" : detail;
}

void InsertionEvidenceFusion::enter_fault(const char * detail) noexcept
{
  lifecycle_active_ = false;
  snapshot_.state = InsertionEvidenceState::kFault;
  if (!snapshot_.irreversible_region_entered) {
    snapshot_.transfer_status.reset();
  }
  snapshot_.task_preserved = goal_.has_value();
  snapshot_.process_should_exit = false;
  snapshot_.detail = detail == nullptr ? "insertion evidence fault" : detail;
}

void InsertionEvidenceFusion::reset_waiting_withdraw_baselines(TimePoint now) noexcept
{
  traction_history_.clear();
  pending_returning_geometry_.reset();
  // 抽叉尚未发生位移时，某一路首帧晚到或基线过期不代表物理状态改变。
  // 清除四路测量基线，使下一组新帧从零重新对齐；保留任务token、Owner权限代、
  // 已插入/已降叉父事实以及各源最后序号，因而旧帧仍不能重放。
  owner_physical_.reset();
  geometry_received_at_.reset();
  traction_received_at_.reset();
  odometry_received_at_.reset();
  physical_received_at_.reset();
  initial_geometry_longitudinal_m_.reset();
  initial_odom_x_m_.reset();
  initial_odom_y_m_.reset();
  insertion_axis_yaw_rad_.reset();
  last_traction_speed_mps_.reset();
  snapshot_.vision_progress_m = 0.0;
  snapshot_.traction_progress_m = 0.0;
  snapshot_.odometry_progress_m = 0.0;
  visual_handoff_locked_ = false;
  withdraw_stationary_confirmed_ = false;
  latest_odometry_.reset();
  goal_bound_at_ = now;
}

void InsertionEvidenceFusion::clear_goal_samples() noexcept
{
  traction_history_.clear();
  pending_returning_geometry_.reset();
  progress_offset_m_ = 0.0;
  target_travel_m_ = config_.nominal_depth_m +
    config_.fork_tip_x_m - config_.desired_face_x_m;
  initial_face_.reset();
  latest_odometry_.reset();
  latest_feedback_stamp_ = builtin_interfaces::msg::Time();
  physical_unavailable_ = false;
  traction_unavailable_ = false;
  withdraw_seeded_ = false;
  withdraw_stationary_confirmed_ = false;
  owner_physical_.reset();
  geometry_received_at_.reset();
  traction_received_at_.reset();
  odometry_received_at_.reset();
  physical_received_at_.reset();
  goal_bound_at_.reset();
  initial_geometry_longitudinal_m_.reset();
  initial_odom_x_m_.reset();
  initial_odom_y_m_.reset();
  insertion_axis_yaw_rad_.reset();
  last_traction_speed_mps_.reset();
  last_geometry_stamp_ns_ = 0;
  last_odometry_stamp_ns_ = 0;
  last_geometry_revision_ = 0U;
  last_owner_feedback_revision_ = 0U;
  last_owner_health_revision_ = 0U;
  last_physical_revision_ = 0U;
  snapshot_.transfer_status.reset();
  snapshot_.vision_progress_m = 0.0;
  snapshot_.traction_progress_m = 0.0;
  snapshot_.odometry_progress_m = 0.0;
  visual_handoff_locked_ = false;
  snapshot_.irreversible_region_entered = false;
  withdraw_baseline_confirmed_ = false;
}

const char * insertion_evidence_state_name(InsertionEvidenceState state) noexcept
{
  switch (state) {
    case InsertionEvidenceState::kDisabled: return "disabled";
    case InsertionEvidenceState::kInactive: return "inactive";
    case InsertionEvidenceState::kAwaitingGoal: return "awaiting_goal";
    case InsertionEvidenceState::kAwaitingSources: return "awaiting_sources";
    case InsertionEvidenceState::kTracking: return "tracking";
    case InsertionEvidenceState::kOperationalHold: return "operational_hold";
    case InsertionEvidenceState::kManualReviewHold: return "manual_review_hold";
    case InsertionEvidenceState::kComplete: return "complete";
    case InsertionEvidenceState::kFault: return "fault";
    default: return "unknown";
  }
}

}  // namespace tjy_forklift_docking
