#include "tjy_forklift_docking/constrained_retreat_executor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "tjy_forklift_docking/docking_task_profile.hpp"
#include "tjy_forklift_docking/insertion_evidence_fusion.hpp"

namespace tjy_forklift_docking
{
namespace
{

using Feedback = tjy_forklift_interfaces::msg::HardwareFeedback;
using Intent = tjy_forklift_interfaces::msg::VehicleIntent;
using Duration = std::chrono::steady_clock::duration;

Duration seconds(double value)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("retreat duration must be finite and positive");
  }
  return std::chrono::duration_cast<Duration>(std::chrono::duration<double>(value));
}

double normalize_angle(double angle) noexcept
{
  constexpr double kPi = 3.14159265358979323846;
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

bool finite_pose(const geometry_msgs::msg::PoseStamped & pose) noexcept
{
  const auto & p = pose.pose.position;
  const auto & q = pose.pose.orientation;
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
         std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) &&
         std::isfinite(q.w);
}

std::optional<double> planar_yaw(const geometry_msgs::msg::PoseStamped & pose) noexcept
{
  const auto & q = pose.pose.orientation;
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (!std::isfinite(norm) || std::abs(norm - 1.0) > 1.0e-6 ||
    std::abs(q.x) > 1.0e-6 || std::abs(q.y) > 1.0e-6)
  {
    return std::nullopt;
  }
  return normalize_angle(std::atan2(2.0 * q.w * q.z, 1.0 - 2.0 * q.z * q.z));
}

bool same_goal(
  const tjy_forklift_interfaces::action::RetreatClear::Goal & left,
  const tjy_forklift_interfaces::action::RetreatClear::Goal & right) noexcept
{
  return left.mission_epoch == right.mission_epoch &&
         left.action_token == right.action_token && left.station_id == right.station_id &&
         left.clear_pose.header.frame_id == right.clear_pose.header.frame_id &&
         left.clear_pose.pose.position.x == right.clear_pose.pose.position.x &&
         left.clear_pose.pose.position.y == right.clear_pose.pose.position.y &&
         left.clear_pose.pose.position.z == right.clear_pose.pose.position.z &&
         left.clear_pose.pose.orientation.x == right.clear_pose.pose.orientation.x &&
         left.clear_pose.pose.orientation.y == right.clear_pose.pose.orientation.y &&
         left.clear_pose.pose.orientation.z == right.clear_pose.pose.orientation.z &&
         left.clear_pose.pose.orientation.w == right.clear_pose.pose.orientation.w;
}

bool same_pose(
  const tjy_forklift_config::Pose2d & left,
  const tjy_forklift_config::Pose2d & right) noexcept
{
  return left.x_m == right.x_m && left.y_m == right.y_m &&
         left.yaw_rad == right.yaw_rad;
}

}  // namespace

std::optional<ObservedRetreatSegment> make_observed_retreat_segment(
  const VerifiedInsertionPath & path,
  const geometry_msgs::msg::TransformStamped & odometry_to_map,
  const std::string & map_frame)
{
  geometry_msgs::msg::PoseStamped rotation;
  rotation.pose.orientation = odometry_to_map.transform.rotation;
  const auto yaw = planar_yaw(rotation);
  const auto & translation = odometry_to_map.transform.translation;
  const auto finite = [](const auto & p) {
      return std::isfinite(p.x) && std::isfinite(p.y) &&
             std::isfinite(p.theta) && std::abs(p.theta) <= 3.14159265358979323846;
    };
  if (path.mission_epoch == 0U || path.action_token == 0U ||
    path.frame_id.empty() || map_frame.empty() ||
    odometry_to_map.child_frame_id != path.frame_id ||
    odometry_to_map.header.frame_id != map_frame || !yaw.has_value() ||
    !std::isfinite(translation.x) || !std::isfinite(translation.y) ||
    !finite(path.entry_pose) || !finite(path.inserted_pose))
  {
    return std::nullopt;
  }
  const auto transform = [&](const auto & p) {
      return tjy_forklift_config::Pose2d{
        translation.x + std::cos(*yaw) * p.x - std::sin(*yaw) * p.y,
        translation.y + std::sin(*yaw) * p.x + std::cos(*yaw) * p.y,
        normalize_angle(*yaw + p.theta)};
    };
  return ObservedRetreatSegment{
    {path.mission_epoch, path.action_token},
    transform(path.entry_pose), transform(path.inserted_pose), path.travel_target_m};
}

ConstrainedRetreatConfig make_constrained_retreat_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission)
{
  ConstrainedRetreatConfig output{
    mission.frame_id,
    vehicle.base_frame,
    seconds(vehicle.can.intent_timeout_s),
    seconds(vehicle.can.safety_gate_timeout_s),
    seconds(mission.localization.tracked_pose_timeout_s),
    seconds(mission.docking_runtime.precision_action_timeout_s),
    seconds(mission.docking_runtime.precision_intent_publish_period_s),
    vehicle.motion.precision_speed_min_mps,
    vehicle.motion.precision_speed_max_mps,
    vehicle.motion.pickup_outside_speed_max_mps,
    vehicle.motion.retreat_speed_max_mps,
    vehicle.motion.transfer_acceleration_mps2,
    mission.docking_runtime.precision_longitudinal_gain,
    mission.navigation.nav2.goal_xy_tolerance_m,
    mission.acceptance.pickup_lateral_tolerance_m,
    mission.acceptance.placement_yaw_tolerance_rad,
    vehicle.motion.effective_wheelbase_m,
    vehicle.motion.docking_correction_steering_limit_deg *
    3.14159265358979323846 / 180.0,
    mission.acceptance.pickup_correction_max_lateral_error_m,
    mission.acceptance.pickup_correction_max_heading_error_rad,
    mission.acceptance.pickup_initial_pivot_axis_admission_m};
  if (output.map_frame.empty() || output.base_frame.empty() ||
    output.publish_period >= output.owner_feedback_timeout ||
    output.speed_min_mps <= 0.0 || output.speed_max_mps < output.speed_min_mps ||
    output.pickup_outside_speed_max_mps < output.speed_min_mps ||
    output.pickup_outside_speed_max_mps > output.speed_max_mps ||
    output.retreat_speed_max_mps < output.speed_min_mps ||
    output.retreat_speed_max_mps > vehicle.motion.cruise_speed_mps ||
    output.transfer_acceleration_mps2 <= 0.0 ||
    output.longitudinal_gain <= 0.0 || output.target_tolerance_m <= 0.0 ||
    output.corridor_lateral_tolerance_m <= 0.0 ||
    output.heading_tolerance_rad <= 0.0 || output.effective_wheelbase_m <= 0.0 ||
    output.correction_steering_limit_rad <= 0.0 ||
    output.correction_max_lateral_error_m < output.corridor_lateral_tolerance_m ||
    output.correction_max_heading_error_rad < output.heading_tolerance_rad ||
    output.initial_pivot_axis_admission_m <= 0.0)
  {
    throw std::invalid_argument("invalid constrained-retreat YAML contract");
  }
  return output;
}

ConstrainedRetreatExecutor::ConstrainedRetreatExecutor(
  tjy_forklift_config::VehicleConfiguration vehicle,
  tjy_forklift_config::MissionConfiguration mission)
: vehicle_(std::move(vehicle)), mission_(std::move(mission)),
  config_(make_constrained_retreat_config(vehicle_, mission_)),
  tracking_frame_(config_.map_frame)
{
  snapshot_.detail = "退离模块未激活";
}

bool ConstrainedRetreatExecutor::activate(TimePoint now) noexcept
{
  if (!accept_time(now) || lifecycle_active_ || fault_latched_ || manual_review_latched_) {
    return false;
  }
  lifecycle_active_ = true;
  snapshot_ = no_output(ConstrainedRetreatState::kIdle, "等待退离动作");
  return true;
}

bool ConstrainedRetreatExecutor::deactivate(TimePoint now) noexcept
{
  if (!accept_time(now) || !lifecycle_active_) {
    return false;
  }
  lifecycle_active_ = false;
  if (goal_.has_value() && snapshot_.state != ConstrainedRetreatState::kSucceeded) {
    enter_manual_review("退离动作中断，需要现场复核");
  } else {
    snapshot_ = no_output(ConstrainedRetreatState::kInactive, "退离模块未激活");
  }
  return true;
}

bool ConstrainedRetreatExecutor::start(
  const DockingTaskProfile & profile, const Goal & goal,
  std::uint64_t owner_authority_epoch,
  TimePoint now, const std::optional<ObservedRetreatSegment> & observed,
  const std::optional<geometry_msgs::msg::TransformStamped> & odometry_to_map) noexcept
{
  if (!accept_time(now) || !lifecycle_active_ || goal_.has_value() ||
    fault_latched_ || manual_review_latched_ || owner_authority_epoch == 0U ||
    goal.mission_epoch == 0U || goal.action_token == 0U ||
    !validate_goal(profile, goal))
  {
    return false;
  }
  if (observed.has_value()) {
    const double travel_target = observed->travel_target_m.value_or(
      vehicle_.geometry.nominal_insertion_depth_m);
    const auto bounded_to_nominal = [this](const auto & measured, const auto & nominal) {
        return std::isfinite(measured.x_m) && std::isfinite(measured.y_m) &&
               std::isfinite(measured.yaw_rad) &&
               std::abs(measured.yaw_rad) <= 3.14159265358979323846 &&
               std::hypot(measured.x_m - nominal.x_m, measured.y_m - nominal.y_m) <=
               config_.correction_max_lateral_error_m &&
               std::abs(normalize_angle(measured.yaw_rad - nominal.yaw_rad)) <=
               config_.heading_tolerance_rad;
      };
    // Camera alignment establishes the actual pallet axis. Returning along the
    // verified insertion reverses that same physical path, rather than steering
    // a raised pallet toward a different chord between nominal map points.
    // Endpoints must stay in the existing reviewed pickup correction envelope;
    // subsequent drift still uses the unchanged narrow corridor and yaw limits.
    if (profile.mode != TransferMode::kPickup ||
      !std::isfinite(travel_target) ||
      travel_target < vehicle_.geometry.nominal_insertion_depth_m ||
      travel_target > mission_.acceptance.pickup_correction_max_distance_m ||
      observed->insertion.mission_epoch != goal.mission_epoch ||
      observed->insertion.action_token == 0U ||
      observed->insertion.action_token >= goal.action_token ||
      !bounded_to_nominal(observed->entry_pose, profile.retreat_clear_pose) ||
      !bounded_to_nominal(observed->inserted_pose, profile.nominal_dock_pose) ||
      std::abs(std::hypot(
        observed->entry_pose.x_m - observed->inserted_pose.x_m,
        observed->entry_pose.y_m - observed->inserted_pose.y_m) -
        travel_target) >
      mission_.docking_runtime.insertion_evidence.consistency_tolerance_m ||
      !configure_segment(observed->inserted_pose, observed->entry_pose, 1.0))
    {
      return false;
    }
  }
  if (odometry_to_map.has_value()) {
    geometry_msgs::msg::PoseStamped rotation;
    rotation.pose.orientation = odometry_to_map->transform.rotation;
    const auto yaw = planar_yaw(rotation);
    const auto & translation = odometry_to_map->transform.translation;
    if (!observed.has_value() || !yaw.has_value() ||
      odometry_to_map->header.frame_id != config_.map_frame ||
      odometry_to_map->child_frame_id != mission_.localization.odom_frame ||
      !std::isfinite(translation.x) || !std::isfinite(translation.y))
    {
      return false;
    }
    // Map admission above remains absolute. Freeze only the physical return
    // segment in odom so a Cartographer global correction cannot bend it.
    const auto in_odometry = [&](const auto & pose) {
        const double x = pose.x_m - translation.x;
        const double y = pose.y_m - translation.y;
        return tjy_forklift_config::Pose2d{
          std::cos(*yaw) * x + std::sin(*yaw) * y,
          -std::sin(*yaw) * x + std::cos(*yaw) * y,
          normalize_angle(pose.yaw_rad - *yaw)};
      };
    if (!configure_segment(
        in_odometry(segment_start_), in_odometry(segment_target_), 1.0))
    {
      return false;
    }
    tracking_frame_ = mission_.localization.odom_frame;
    tracked_pose_.reset();
    pose_received_at_.reset();
  }
  reverse_positioning_ = false;
  pickup_outside_approach_ = false;
  verified_pickup_return_ = observed.has_value();
  loaded_positioning_ = false;
  return begin_active_goal(goal, owner_authority_epoch, now);
}

const std::string & ConstrainedRetreatExecutor::tracking_frame() const noexcept
{
  return tracking_frame_;
}

bool ConstrainedRetreatExecutor::start_dropoff_ingress(
  const DockingTaskProfile & profile, DockingActionIdentity identity,
  std::uint64_t owner_authority_epoch, TimePoint now) noexcept
{
  if (!accept_time(now) || !lifecycle_active_ || goal_.has_value() ||
    fault_latched_ || manual_review_latched_ || owner_authority_epoch == 0U ||
    identity.mission_epoch == 0U || identity.action_token == 0U ||
    profile.mode != TransferMode::kDropoff ||
    (profile.station_id != 2U && profile.station_id != 3U))
  {
    return false;
  }
  try {
    const auto expected = make_docking_task_profile(
      vehicle_, mission_, profile.mission_step, profile.mode, profile.station_id);
    if (profile.station_name != expected.station_name ||
      profile.frame_id != expected.frame_id ||
      !same_pose(profile.reviewed_alignment_pose, expected.reviewed_alignment_pose) ||
      !same_pose(profile.nominal_dock_pose, expected.nominal_dock_pose) ||
      !configure_segment(
        profile.reviewed_alignment_pose, profile.nominal_dock_pose, -1.0))
    {
      return false;
    }
  } catch (...) {
    return false;
  }
  Goal goal;
  goal.mission_epoch = identity.mission_epoch;
  goal.action_token = identity.action_token;
  goal.station_id = profile.station_name;
  reverse_positioning_ = true;
  pickup_outside_approach_ = false;
  loaded_positioning_ = true;
  return begin_active_goal(std::move(goal), owner_authority_epoch, now);
}

bool ConstrainedRetreatExecutor::start_pickup_outside_approach(
  const DockingTaskProfile & profile, DockingActionIdentity identity,
  std::uint64_t owner_authority_epoch, TimePoint now) noexcept
{
  if (!accept_time(now) || !lifecycle_active_ || goal_.has_value() ||
    fault_latched_ || manual_review_latched_ || owner_authority_epoch == 0U ||
    identity.mission_epoch == 0U || identity.action_token == 0U ||
    profile.mode != TransferMode::kPickup || profile.station_id != 1U)
  {
    return false;
  }
  try {
    const auto expected = make_docking_task_profile(
      vehicle_, mission_, profile.mission_step, profile.mode, profile.station_id);
    const tjy_forklift_config::Pose2d pivot_exit{
      profile.navigation_alignment_pose.x_m,
      profile.navigation_alignment_pose.y_m,
      profile.nominal_dock_pose.yaw_rad};
    if (profile.station_name != expected.station_name ||
      profile.frame_id != expected.frame_id ||
      !same_pose(profile.navigation_alignment_pose, expected.navigation_alignment_pose) ||
      !same_pose(profile.reviewed_alignment_pose, expected.reviewed_alignment_pose) ||
      !same_pose(profile.nominal_dock_pose, expected.nominal_dock_pose) ||
      !configure_segment(pivot_exit, profile.reviewed_alignment_pose, -1.0))
    {
      return false;
    }
  } catch (...) {
    return false;
  }
  Goal goal;
  goal.mission_epoch = identity.mission_epoch;
  goal.action_token = identity.action_token;
  goal.station_id = profile.station_name;
  reverse_positioning_ = true;
  pickup_outside_approach_ = true;
  loaded_positioning_ = false;
  return begin_active_goal(std::move(goal), owner_authority_epoch, now);
}

bool ConstrainedRetreatExecutor::start_reverse_positioning(
  const tjy_forklift_config::Pose2d & start,
  const tjy_forklift_config::Pose2d & target,
  DockingActionIdentity identity, std::uint64_t owner_authority_epoch,
  TimePoint now) noexcept
{
  if (!accept_time(now) || !lifecycle_active_ || goal_.has_value() ||
    fault_latched_ || manual_review_latched_ || owner_authority_epoch == 0U ||
    identity.mission_epoch == 0U || identity.action_token == 0U ||
    !configure_segment(start, target, -1.0, true))
  {
    return false;
  }
  Goal goal;
  goal.mission_epoch = identity.mission_epoch;
  goal.action_token = identity.action_token;
  goal.station_id = "station_4";
  reverse_positioning_ = true;
  pickup_outside_approach_ = false;
  loaded_positioning_ = false;
  return begin_active_goal(std::move(goal), owner_authority_epoch, now);
}

bool ConstrainedRetreatExecutor::begin_active_goal(
  Goal goal, std::uint64_t owner_authority_epoch, TimePoint now) noexcept
{
  goal_ = std::move(goal);
  owner_authority_epoch_ = owner_authority_epoch;
  goal_started_at_ = now;
  owner_feedback_.reset();
  owner_received_at_.reset();
  owner_acknowledged_ = false;
  initial_park_pending_ = true;
  motion_started_ = false;
  target_park_emitted_ = false;
  stationary_feedback_floor_ = 0U;
  snapshot_ = no_output(
    ConstrainedRetreatState::kAwaitingOwner,
    reverse_positioning_ ? "等待唯一Owner确认定位约束倒车控制权" :
    "等待唯一Owner确认退离控制权");
  return true;
}

bool ConstrainedRetreatExecutor::release_goal(
  DockingActionIdentity identity, TimePoint now) noexcept
{
  // Loaded ingress has not lowered or transferred the pallet. Its absolute map
  // goal remains reversible even after partial travel. Only a geometry miss
  // may return to Nav2, after PARK and a newer healthy zero-speed sample.
  const bool stopped_for_alignment = loaded_positioning_ &&
    snapshot_.state == ConstrainedRetreatState::kAlignmentRequired &&
    inputs_fresh(now) &&
    owner_feedback_->feedback_revision > stationary_feedback_floor_ &&
    owner_feedback_->traction_speed_mps == 0.0 &&
    std::abs(owner_feedback_->fork_height_m - vehicle_.fork.transport_height_m) <=
    vehicle_.fork.transport_tolerance_m;
  if (!accept_time(now) || !lifecycle_active_ ||
    (snapshot_.state != ConstrainedRetreatState::kSucceeded && !stopped_for_alignment) ||
    !identity_matches(identity))
  {
    return false;
  }
  manual_review_latched_ = false;
  clear_action_state();
  snapshot_ = no_output(ConstrainedRetreatState::kIdle, "退离完成，等待下一动作");
  return true;
}

bool ConstrainedRetreatExecutor::observe_owner_feedback(
  const Feedback & feedback, TimePoint received_at) noexcept
{
  if (!accept_time(received_at) || feedback.header.frame_id != config_.base_frame ||
    feedback.feedback_revision == 0U || feedback.health_revision == 0U ||
    feedback.feedback_revision < last_owner_feedback_revision_)
  {
    enter_fault("唯一Owner反馈无效或版本回退");
    return false;
  }
  last_owner_feedback_revision_ = feedback.feedback_revision;
  owner_feedback_ = feedback;
  owner_received_at_ = received_at;
  if (!goal_.has_value()) {
    return true;
  }
  if (feedback.accepted_authority_epoch > owner_authority_epoch_) {
    enter_manual_review("退离期间Owner控制权已切换到更新动作");
    return false;
  }
  const bool exact_identity = feedback.authority_ack_valid &&
    feedback.accepted_authority == Feedback::AUTHORITY_DOCKING &&
    feedback.accepted_authority_epoch == owner_authority_epoch_;
  const bool exact = exact_identity && owner_healthy(feedback);
  if (exact) {
    owner_acknowledged_ = true;
    return true;
  }
  // 运动开始后的短时健康/确认缺口不能变成人工永久锁。保留已确认过的
  // Owner身份只为让tick立即发布PARK；inputs_fresh仍会拒绝任何运动，
  // 只有同一权限代恢复为健康反馈后才会从当前map位姿继续。
  if (!motion_started_) {
    owner_acknowledged_ = false;
  }
  return false;
}

bool ConstrainedRetreatExecutor::observe_safety_gate(
  const tjy_forklift_interfaces::msg::SafetyGate & gate,
  TimePoint received_at) noexcept
{
  if (!accept_time(received_at) || gate.header.frame_id != config_.base_frame ||
    gate.gate_revision == 0U || gate.gate_revision < last_safety_revision_ ||
    (gate.motion_permitted && gate.hard_hold_mask != 0U))
  {
    enter_fault("SafetyGate无效、矛盾或版本回退");
    return false;
  }
  last_safety_revision_ = gate.gate_revision;
  safety_gate_ = gate;
  safety_received_at_ = received_at;
  return true;
}

bool ConstrainedRetreatExecutor::observe_localization_quality(
  const tjy_forklift_interfaces::msg::LocalizationQuality & quality,
  TimePoint received_at) noexcept
{
  if (!accept_time(received_at) || quality.header.frame_id != config_.map_frame ||
    quality.revision == 0U || quality.revision < last_localization_revision_)
  {
    enter_fault("定位质量无效或版本回退");
    return false;
  }
  last_localization_revision_ = quality.revision;
  localization_quality_ = quality;
  localization_received_at_ = received_at;
  return true;
}

bool ConstrainedRetreatExecutor::observe_tracked_pose(
  const geometry_msgs::msg::PoseStamped & pose, TimePoint received_at) noexcept
{
  if (!accept_time(received_at) || pose.header.frame_id != tracking_frame_ ||
    !finite_pose(pose) || !planar_yaw(pose).has_value())
  {
    enter_fault("车体位姿与当前直线控制坐标系不一致或不是有限平面位姿");
    return false;
  }
  tracked_pose_ = pose;
  pose_received_at_ = received_at;
  return true;
}

ConstrainedRetreatSnapshot ConstrainedRetreatExecutor::tick(TimePoint now) noexcept
{
  if (!accept_time(now)) {
    return snapshot_;
  }
  if (fault_latched_ || manual_review_latched_ ||
    snapshot_.state == ConstrainedRetreatState::kAlignmentRequired)
  {
    return owner_acknowledged_ ? emit_park(snapshot_.state, snapshot_.detail.c_str()) : snapshot_;
  }
  if (!lifecycle_active_) {
    return owner_acknowledged_ ?
      emit_park(ConstrainedRetreatState::kInactive, "退离模块未激活") : snapshot_;
  }
  if (!goal_.has_value()) {
    return no_output(ConstrainedRetreatState::kIdle, "等待退离动作");
  }
  if (!owner_acknowledged_) {
    return no_output(ConstrainedRetreatState::kAwaitingOwner, "等待唯一Owner确认退离控制权");
  }
  if (initial_park_pending_) {
    initial_park_pending_ = false;
    return emit_park(
      ConstrainedRetreatState::kAwaitingInputs,
      "新控制权先发送PARK，再允许直线退离");
  }
  if (!inputs_fresh(now)) {
    // 短时反馈/定位缺口只停车等待，不把已经开始的直线动作变成人工永久锁。
    // 恢复后会先用当前map位姿重新核对走廊；真正偏离走廊仍进入人工复核。
    goal_started_at_ = now;
    return emit_park(
      ConstrainedRetreatState::kOperationalHold,
      "等待新鲜Owner、Safety、定位和车体位姿");
  }
  const bool safety_holding =
    !safety_gate_->motion_permitted || safety_gate_->hard_hold_mask != 0U;
  if (!localization_quality_->motion_permitted)
  {
    // 障碍或定位暂时保持不属于动作执行时间。移开障碍后继续同一目标，
    // 不能因为等待超过60秒升级为人工复核。
    goal_started_at_ = now;
    return emit_park(
      ConstrainedRetreatState::kOperationalHold,
      "近场Safety或定位暂时保持当前退离任务");
  }
  // Safety owns near-field admission at the CAN Owner. Keep a current,
  // geometrically verified desired direction while it holds, otherwise PARK
  // makes both ends active and a pallet behind prevents moving away forever.
  // Missing inputs/localization and invalid geometry still emit PARK here.
  if (safety_holding) {goal_started_at_ = now;}
  if (!goal_started_at_.has_value() || now - *goal_started_at_ >= config_.action_timeout) {
    enter_manual_review("定位约束直线动作在持续获准运动时超时");
    return emit_park(snapshot_.state, snapshot_.detail.c_str());
  }

  if ((verified_pickup_return_ || loaded_positioning_) &&
    std::abs(owner_feedback_->fork_height_m - vehicle_.fork.transport_height_m) >
    vehicle_.fork.transport_tolerance_m)
  {
    // A restored ingress checkpoint must not reuse an old height success after
    // a parked pallet has settled. Keep the same absolute 20 cm / 5 mm policy;
    // never lower or re-lift implicitly inside this positioning primitive.
    enter_manual_review("载货定位动作的实时货叉高度不在运输容差内");
    return emit_park(snapshot_.state, snapshot_.detail.c_str());
  }
  if (verified_pickup_return_ && !motion_started_ &&
    (!safety_gate_->stationary_feedback_fresh || !safety_gate_->stationary))
  {
    return emit_park(ConstrainedRetreatState::kOperationalHold, "取货退离前等待新鲜连续零速确认");
  }
  double remaining_m = 0.0;
  bool target_reached = false;
  if (!evaluate_pose(remaining_m, target_reached)) {
    if (loaded_positioning_) {
      // Preserve the configured placement lane. Before lowering, a missed lane needs
      // a new collision-checked Nav2 approach, not a replay of distance already
      // travelled. Latch PARK until release_goal obtains new stopped feedback.
      stationary_feedback_floor_ = owner_feedback_->feedback_revision;
      return emit_park(ConstrainedRetreatState::kAlignmentRequired,
        "载货入位偏离核准走廊，停车后交回Nav2重新对齐");
    }
    enter_manual_review("车体离开YAML核准的直线退离走廊");
    return emit_park(snapshot_.state, snapshot_.detail.c_str());
  }
  snapshot_.distance_remaining_m = remaining_m;
  if (target_reached || target_park_emitted_) {
    if (!target_park_emitted_) {
      target_park_emitted_ = true;
      stationary_feedback_floor_ = owner_feedback_->feedback_revision;
      return emit_park(
        ConstrainedRetreatState::kAwaitingStationaryProof,
        "已到退离目标，等待更新的零轮速反馈");
    }
    if (owner_feedback_->feedback_revision <= stationary_feedback_floor_ ||
      !owner_feedback_->traction_valid || owner_feedback_->traction_speed_mps != 0.0)
    {
      return emit_park(
        ConstrainedRetreatState::kAwaitingStationaryProof,
        "退离目标已发送PARK，等待零轮速确认");
    }
    if (!target_reached) {
      // A later pose estimate must never restart traction after the terminal
      // PARK. Keep the original geometry checks and await consistent arrival.
      return emit_park(
        ConstrainedRetreatState::kAwaitingStationaryProof,
        "到点停车后位置估计变化，保持PARK等待到点证据");
    }
    snapshot_ = emit_park(
      ConstrainedRetreatState::kSucceeded,
      "退离目标和零轮速均已确认");
    return snapshot_;
  }

  const double speed_limit = pickup_outside_approach_ ?
    config_.pickup_outside_speed_max_mps :
    (reverse_positioning_ ? config_.speed_max_mps : config_.retreat_speed_max_mps);
  double speed = std::clamp(
    config_.longitudinal_gain * remaining_m,
    config_.speed_min_mps, speed_limit);
  if (!reverse_positioning_) {
    const double elapsed_s = last_retreat_command_at_.has_value() ?
      std::chrono::duration<double>(now - *last_retreat_command_at_).count() : 0.0;
    speed = std::min(speed, std::max(config_.speed_min_mps,
      last_retreat_speed_mps_ + config_.transfer_acceleration_mps2 * elapsed_s));
  }
  double angular = 0.0;
  if (!verified_pickup_return_) {
    // An admitted position/yaw error needs closed-loop steering even on a
    // nominally straight lane. Zero steering merely preserves that error and
    // can drive the vehicle out of its corridor. The same bounded Hermite law
    // handles reverse positioning and empty retreat after proven fork clearance.
    // Verified loaded pickup return stays on its measured insertion axis.
    // 下式是一段以当前map位姿为起点、pre-dock位姿为终点的三次Hermite
    // 曲线曲率；只生成同一个倒车动作的转向意图，不新增流程或状态。
    const auto yaw = *planar_yaw(*tracked_pose_);
    const double dx = segment_target_.x_m - tracked_pose_->pose.position.x;
    const double dy = segment_target_.y_m - tracked_pose_->pose.position.y;
    const double longitudinal_m = std::cos(yaw) * dx + std::sin(yaw) * dy;
    const double lateral_m = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    const double heading_error_rad = normalize_angle(segment_target_.yaw_rad - yaw);
    const double heading_cos = std::cos(heading_error_rad);
    const double heading_sin = std::sin(heading_error_rad);
    const double distance_m = motion_sign_ * (
      longitudinal_m * heading_cos + lateral_m * heading_sin);
    const double axis_error_m =
      lateral_m * heading_cos - longitudinal_m * heading_sin;
    const double curve_length_m = std::max(distance_m, config_.target_tolerance_m);
    const double slope = -std::tan(heading_error_rad);
    const double curvature =
      (-4.0 * motion_sign_ * slope / curve_length_m +
      6.0 * axis_error_m / (curve_length_m * curve_length_m)) /
      std::pow(1.0 + slope * slope, 1.5);
    double steering = std::clamp(
      std::atan(config_.effective_wheelbase_m * curvature),
      -config_.correction_steering_limit_rad,
      config_.correction_steering_limit_rad);
    const double tolerance = vehicle_.steering.target_reached_tolerance_deg *
      3.14159265358979323846 / 180.0;
    const double heading_limit = pickup_outside_approach_ ?
      config_.correction_max_heading_error_rad : config_.heading_tolerance_rad;
    const double soft_limit = std::max(tolerance, heading_limit - tolerance);
    // Every corrected lane needs heading margin for the same delayed steering,
    // including loaded placement. Reverse travel changes the yaw-rate sign.
    const double heading_error = snapshot_.heading_error_rad;
    const double heading_magnitude = std::abs(heading_error);
    if (motion_sign_ * steering * heading_error > 0.0) {
      steering *= std::clamp(
        (soft_limit - heading_magnitude) / soft_limit, 0.0, 1.0);
    }
    // Zero curvature only preserves a near-limit heading. Restore heading
    // margin actively so small delayed-pose convergence cannot consume it.
    // Blend continuously from the existing soft bound to the hard bound;
    // keep a stronger heading-restoring Hermite command when one exists.
    const double restore_weight = std::clamp(
      (heading_magnitude - soft_limit) / tolerance, 0.0, 1.0);
    const double restoring_steering = restore_weight * std::clamp(
      std::atan(-motion_sign_ * 2.0 * config_.effective_wheelbase_m *
        std::sin(heading_error) / curve_length_m),
      -config_.correction_steering_limit_rad, config_.correction_steering_limit_rad);
    if (restore_weight > 0.0 && motion_sign_ * steering * heading_error >
      motion_sign_ * restoring_steering * heading_error)
    {
      steering = restoring_steering;
    }
    if (!motion_started_ && reverse_positioning_ && !loaded_positioning_ &&
      !pickup_outside_approach_ && std::abs(snapshot_.heading_error_rad) > soft_limit &&
      std::abs(owner_feedback_->steering_angle_rad) > tolerance &&
      motion_sign_ * owner_feedback_->steering_angle_rad * snapshot_.heading_error_rad > 0.0)
    {
      // A resumed absolute reverse can start close to the existing yaw limit.
      // Correct a physically opposite wheel while parked rather than spend the
      // remaining heading margin catching up. This fixed-goal preparation does
      // not gate ordinary navigation or re-arm during continuous motion.
      static_cast<void>(emit_park(ConstrainedRetreatState::kAwaitingInputs,
          "空车倒入起步舵角将增大临界航向误差，先停车纠正舵角"));
      if (snapshot_.publish_intent && safety_gate_->stationary_feedback_fresh &&
        safety_gate_->stationary && owner_feedback_->traction_speed_mps == 0.0)
      {
        snapshot_.intent.kind = Intent::KIND_STEERING_PREPARATION;
        snapshot_.intent.steering_target_rad = steering;
      }
      return snapshot_;
    }
    if (!pickup_outside_approach_) {
      // Do not traverse a short placement lane at full speed while the real
      // steering wheel is still catching up. Keep moving at the configured
      // minimum; the existing steering acknowledgement tolerance supplies the
      // angular scale, without a new delay or steering-rate assumption.
      const double error = std::abs(steering - owner_feedback_->steering_angle_rad);
      speed = std::max(config_.speed_min_mps,
        speed * tolerance / std::max(tolerance, error));
    }
    angular = motion_sign_ * speed * std::tan(steering) /
      config_.effective_wheelbase_m;
  }
  if (!safety_holding) {motion_started_ = true;}
  if (!reverse_positioning_) {
    last_retreat_command_at_ = safety_holding ? std::nullopt : std::optional<TimePoint>(now);
    last_retreat_speed_mps_ = safety_holding ? 0.0 : speed;
  }
  static_cast<void>(emit_motion(motion_sign_ * speed, remaining_m, angular));
  if (safety_holding) {
    snapshot_.state = ConstrainedRetreatState::kOperationalHold;
    snapshot_.detail = "近场Safety保持停车，向唯一Owner声明已核验的退离方向";
  }
  return snapshot_;
}

ConstrainedRetreatSnapshot ConstrainedRetreatExecutor::snapshot() const
{
  return snapshot_;
}

bool ConstrainedRetreatExecutor::accept_time(TimePoint now) noexcept
{
  if (last_time_.has_value() && now < *last_time_) {
    enter_fault("稳态时钟回退");
    return false;
  }
  last_time_ = now;
  return true;
}

bool ConstrainedRetreatExecutor::identity_matches(DockingActionIdentity identity) const noexcept
{
  return goal_.has_value() && goal_->mission_epoch == identity.mission_epoch &&
         goal_->action_token == identity.action_token;
}

bool ConstrainedRetreatExecutor::owner_healthy(const Feedback & feedback) const noexcept
{
  return feedback.traction_valid && feedback.steering_valid &&
         feedback.fork_height_valid && feedback.controller_fault_valid &&
         std::isfinite(feedback.traction_speed_mps) &&
         std::isfinite(feedback.steering_angle_rad) &&
         std::isfinite(feedback.fork_height_m) &&
         feedback.controller_fault_code == 0U && feedback.persistent_health_reasons == 0U &&
         feedback.transient_health_reasons == 0U &&
         feedback.persistent_stale_feedback_mask == 0U &&
         feedback.transient_stale_feedback_mask == 0U &&
         feedback.drive_lift_link_state == Feedback::LINK_ERROR_ACTIVE &&
         feedback.steering_link_state == Feedback::LINK_ERROR_ACTIVE;
}

bool ConstrainedRetreatExecutor::inputs_fresh(TimePoint now) const noexcept
{
  return owner_feedback_.has_value() && safety_gate_.has_value() &&
         localization_quality_.has_value() && tracked_pose_.has_value() &&
         owner_received_at_.has_value() && safety_received_at_.has_value() &&
         localization_received_at_.has_value() && pose_received_at_.has_value() &&
         now >= *owner_received_at_ && now - *owner_received_at_ < config_.owner_feedback_timeout &&
         now >= *safety_received_at_ && now - *safety_received_at_ < config_.safety_timeout &&
         now >= *localization_received_at_ &&
         now - *localization_received_at_ < config_.localization_timeout &&
         now >= *pose_received_at_ && now - *pose_received_at_ < config_.localization_timeout &&
         owner_feedback_->authority_ack_valid &&
         owner_feedback_->accepted_authority == Feedback::AUTHORITY_DOCKING &&
         owner_feedback_->accepted_authority_epoch == owner_authority_epoch_ &&
         owner_healthy(*owner_feedback_);
}

bool ConstrainedRetreatExecutor::validate_goal(
  const DockingTaskProfile & profile, const Goal & goal) noexcept
{
  try {
    if (goal.clear_pose.header.frame_id != config_.map_frame) {
      return false;
    }
    const auto expected = make_retreat_clear_goal(
      profile,
      {DockingPhase::kRetreatClear, DockingAction::kRetreatClear,
        goal.mission_epoch, 1U, goal.action_token, true, false},
      vehicle_, mission_);
    if (!same_goal(expected, goal)) {
      return false;
    }
    // 抽叉按已验证的物理行程结束，并不保证恰好到达地图pre-dock点。
    // dock到clear的完整核准线段包含所有合法抽叉终点，当前位置决定剩余路程。
    return configure_segment(profile.nominal_dock_pose, profile.retreat_clear_pose, 1.0);
  } catch (...) {
    return false;
  }
}

bool ConstrainedRetreatExecutor::configure_segment(
  const tjy_forklift_config::Pose2d & start,
  const tjy_forklift_config::Pose2d & target, double motion_sign,
  bool allow_reached_position) noexcept
{
  segment_start_ = start;
  segment_target_ = target;
  motion_sign_ = motion_sign;
  const double dx = segment_target_.x_m - segment_start_.x_m;
  const double dy = segment_target_.y_m - segment_start_.y_m;
  segment_length_m_ = std::hypot(dx, dy);
  if (!std::isfinite(segment_length_m_) ||
    (motion_sign_ != 1.0 && motion_sign_ != -1.0))
  {
    return false;
  }
  if (segment_length_m_ <= config_.target_tolerance_m) {
    if (!allow_reached_position ||
      !std::isfinite(start.yaw_rad) || !std::isfinite(target.yaw_rad) ||
      std::abs(normalize_angle(start.yaw_rad - target.yaw_rad)) > config_.heading_tolerance_rad)
    {
      return false;
    }
    // A restored empty-parking action may already be at its absolute endpoint.
    // Use the target heading as the zero-length axis. Fresh PARK/zero-speed
    // proof is still required by tick before handing off to the final Pivot.
    segment_start_ = target;
    segment_length_m_ = 0.0;
    segment_unit_x_ = motion_sign * std::cos(target.yaw_rad);
    segment_unit_y_ = motion_sign * std::sin(target.yaw_rad);
    return true;
  }
  segment_unit_x_ = dx / segment_length_m_;
  segment_unit_y_ = dy / segment_length_m_;
  constexpr double kPi = 3.14159265358979323846;
  const double travel_yaw = std::atan2(segment_unit_y_, segment_unit_x_);
  const double body_yaw = motion_sign_ > 0.0 ? travel_yaw :
    normalize_angle(travel_yaw + kPi);
  return std::abs(normalize_angle(segment_start_.yaw_rad - body_yaw)) <=
         config_.heading_tolerance_rad &&
         std::abs(normalize_angle(segment_target_.yaw_rad - body_yaw)) <=
         config_.heading_tolerance_rad;
}

bool ConstrainedRetreatExecutor::evaluate_pose(
  double & remaining_m, bool & target_reached) noexcept
{
  const auto yaw = planar_yaw(*tracked_pose_);
  if (!yaw.has_value()) {
    return false;
  }
  const double x = tracked_pose_->pose.position.x;
  const double y = tracked_pose_->pose.position.y;
  const double relative_x = x - segment_start_.x_m;
  const double relative_y = y - segment_start_.y_m;
  const double progress = relative_x * segment_unit_x_ + relative_y * segment_unit_y_;
  const double lateral = -relative_x * segment_unit_y_ + relative_y * segment_unit_x_;
  constexpr double kPi = 3.14159265358979323846;
  const double travel_yaw = std::atan2(segment_unit_y_, segment_unit_x_);
  const double expected_yaw = motion_sign_ > 0.0 ? travel_yaw :
    normalize_angle(travel_yaw + kPi);
  const double yaw_error = std::abs(normalize_angle(*yaw - expected_yaw));
  snapshot_.lateral_error_m = lateral;
  snapshot_.heading_error_rad = normalize_angle(*yaw - expected_yaw);
  snapshot_.progress_m = progress;
  remaining_m = std::max(0.0, segment_length_m_ - progress);
  snapshot_.distance_remaining_m = remaining_m;
  // 取货进场到pre-dock位置后必须立即停车，不得为追航向继续越过目标。
  // 正常航向收敛由上游Hermite曲线完成；若实车仍有异常残差，则交给
  // D435i的现有包络判定和一次有界兜底，不用盲目继续倒车换取角度。
  // This outside waypoint hands lateral/yaw closure to the admitted D435i
  // envelope below. A short retry cannot remove transverse error by continuing
  // past its longitudinal endpoint. Placement retains its XY goal.
  // Placement is governed by its own YAML acceptance. Road-arrival and pickup
  // tolerances describe different handoffs and must not narrow this action.
  const double target_tolerance_m = loaded_positioning_ ?
    mission_.acceptance.placement_center_tolerance_m : config_.target_tolerance_m;
  const double end_margin_m = verified_pickup_return_ ?
    mission_.docking_runtime.insertion_evidence.consistency_tolerance_m : target_tolerance_m;
  // The verified pickup return retraces a measured insertion axis without
  // lateral steering under the raised pallet. Complete on its travelled axis,
  // within the same admitted displacement-evidence budget, instead of chasing an XY
  // sphere smaller than the transverse estimate already admitted below.
  const bool axis_reached = progress >= segment_length_m_ - target_tolerance_m &&
    progress <= segment_length_m_ + end_margin_m;
  const bool position_reached = (verified_pickup_return_ || pickup_outside_approach_) ?
    axis_reached :
    std::hypot(x - segment_target_.x_m, y - segment_target_.y_m) <=
    target_tolerance_m;
  target_reached = position_reached &&
    (pickup_outside_approach_ ||
    std::abs(normalize_angle(*yaw - segment_target_.yaw_rad)) <=
    config_.heading_tolerance_rad);
  // Pivot或一次短时反馈等待后，车辆可能已经越过理论起点。能否继续只由
  // 同一核准线段的横向、航向和前后边界决定；重复要求“离起点5 cm内”会把
  // 仍在安全走廊内的正常位置误判成故障，并不能提供额外几何保护。
  double lateral_limit = config_.corridor_lateral_tolerance_m;
  if (pickup_outside_approach_) {
    lateral_limit = config_.correction_max_lateral_error_m;
  } else if (loaded_positioning_) {
    // Nav2/Pivot hands off a bounded starting position, while placement defines
    // the final pallet error. Close the existing Pivot admission linearly over
    // the approach instead of rejecting a correctable start with the final
    // tolerance. The absolute endpoint and 3-degree heading checks stay active.
    const double remaining_fraction = std::clamp(remaining_m / segment_length_m_, 0.0, 1.0);
    lateral_limit = mission_.acceptance.placement_center_tolerance_m +
      remaining_fraction * std::max(0.0, config_.initial_pivot_axis_admission_m -
      mission_.acceptance.placement_center_tolerance_m);
  } else if (!reverse_positioning_) {
    // After proven full fork travel, retreat uses that same YAML displacement
    // evidence budget. C32 can settle by centimetres at zero wheel speed.
    // Pickup/placement alignment and target completion retain their own limits.
    lateral_limit = mission_.docking_runtime.insertion_evidence.consistency_tolerance_m;
  }
  const double heading_limit = pickup_outside_approach_ ?
    config_.correction_max_heading_error_rad : config_.heading_tolerance_rad;
  double start_margin = target_tolerance_m;
  if (pickup_outside_approach_) {
    start_margin = config_.initial_pivot_axis_admission_m;
  } else if (reverse_positioning_) {
    // Nav2 arrival error and the already admitted Pivot center drift can add
    // along this empty approach line. Both bounds come from the same YAML as
    // their upstream owners. Transverse and yaw admission stay independent.
    start_margin += config_.correction_max_lateral_error_m;
  }
  if (std::abs(lateral) > lateral_limit ||
    yaw_error > heading_limit ||
    progress < -start_margin ||
    progress > segment_length_m_ + end_margin_m)
  {
    return false;
  }
  remaining_m = std::max(0.0, segment_length_m_ - progress);
  return true;
}

ConstrainedRetreatSnapshot ConstrainedRetreatExecutor::emit_park(
  ConstrainedRetreatState state, const char * detail) noexcept
{
  last_retreat_command_at_.reset();
  last_retreat_speed_mps_ = 0.0;
  if (!owner_acknowledged_ || !goal_.has_value() || !next_sequence()) {
    return no_output(state, detail);
  }
  snapshot_.state = state;
  snapshot_.publish_intent = true;
  snapshot_.intent = Intent();
  snapshot_.intent.header.frame_id = config_.base_frame;
  snapshot_.intent.source = Intent::SOURCE_DOCKING;
  snapshot_.intent.authority_epoch = owner_authority_epoch_;
  snapshot_.intent.sequence = sequence_;
  snapshot_.intent.kind = Intent::KIND_PARK;
  snapshot_.task_preserved = state != ConstrainedRetreatState::kSucceeded;
  snapshot_.process_should_exit = false;
  snapshot_.detail = detail;
  return snapshot_;
}

ConstrainedRetreatSnapshot ConstrainedRetreatExecutor::emit_motion(
  double speed_mps, double remaining_m, double angular_z_rad_s) noexcept
{
  if (!std::isfinite(speed_mps) || !std::isfinite(angular_z_rad_s) ||
    !next_sequence())
  {
    return snapshot_;
  }
  snapshot_.state = ConstrainedRetreatState::kMoving;
  snapshot_.publish_intent = true;
  snapshot_.intent = Intent();
  snapshot_.intent.header.frame_id = config_.base_frame;
  snapshot_.intent.source = Intent::SOURCE_DOCKING;
  snapshot_.intent.authority_epoch = owner_authority_epoch_;
  snapshot_.intent.sequence = sequence_;
  snapshot_.intent.kind = Intent::KIND_BASE_MOTION;
  snapshot_.intent.linear_x_mps = speed_mps;
  snapshot_.intent.angular_z_rad_s = angular_z_rad_s;
  snapshot_.distance_remaining_m = remaining_m;
  snapshot_.task_preserved = true;
  snapshot_.process_should_exit = false;
  snapshot_.detail = pickup_outside_approach_ ?
    "沿map核准通道低速进入取货pre-dock" :
    (reverse_positioning_ ? "沿YAML核准中心线低速倒车" :
    "沿YAML核准直线段低速退离");
  return snapshot_;
}

ConstrainedRetreatSnapshot ConstrainedRetreatExecutor::no_output(
  ConstrainedRetreatState state, const char * detail) noexcept
{
  snapshot_.state = state;
  snapshot_.publish_intent = false;
  last_retreat_command_at_.reset();
  last_retreat_speed_mps_ = 0.0;
  snapshot_.intent = Intent();
  snapshot_.task_preserved = goal_.has_value() && state != ConstrainedRetreatState::kSucceeded;
  snapshot_.process_should_exit = false;
  snapshot_.detail = detail;
  return snapshot_;
}

void ConstrainedRetreatExecutor::enter_manual_review(const char * detail) noexcept
{
  manual_review_latched_ = true;
  snapshot_.state = ConstrainedRetreatState::kManualReviewHold;
  snapshot_.publish_intent = false;
  snapshot_.task_preserved = goal_.has_value();
  snapshot_.process_should_exit = false;
  snapshot_.detail = detail;
}

void ConstrainedRetreatExecutor::enter_fault(const char * detail) noexcept
{
  fault_latched_ = true;
  snapshot_.state = ConstrainedRetreatState::kPersistentFaultHold;
  snapshot_.publish_intent = false;
  snapshot_.task_preserved = goal_.has_value();
  snapshot_.process_should_exit = false;
  snapshot_.detail = detail;
}

bool ConstrainedRetreatExecutor::next_sequence() noexcept
{
  if (sequence_ == std::numeric_limits<std::uint64_t>::max()) {
    enter_fault("VehicleIntent序号耗尽");
    return false;
  }
  ++sequence_;
  return true;
}

void ConstrainedRetreatExecutor::clear_action_state() noexcept
{
  tracking_frame_ = config_.map_frame;
  tracked_pose_.reset();
  pose_received_at_.reset();
  verified_pickup_return_ = false;
  loaded_positioning_ = false;
  goal_.reset();
  goal_started_at_.reset();
  owner_feedback_.reset();
  owner_received_at_.reset();
  owner_authority_epoch_ = 0U;
  owner_acknowledged_ = false;
  initial_park_pending_ = false;
  motion_started_ = false;
  target_park_emitted_ = false;
  stationary_feedback_floor_ = 0U;
  motion_sign_ = 1.0;
  reverse_positioning_ = false;
  pickup_outside_approach_ = false;
}

const char * constrained_retreat_state_name(ConstrainedRetreatState state) noexcept
{
  switch (state) {
    case ConstrainedRetreatState::kInactive: return "inactive";
    case ConstrainedRetreatState::kIdle: return "idle";
    case ConstrainedRetreatState::kAwaitingOwner: return "awaiting_owner";
    case ConstrainedRetreatState::kAwaitingInputs: return "awaiting_inputs";
    case ConstrainedRetreatState::kOperationalHold: return "operational_hold";
    case ConstrainedRetreatState::kMoving: return "moving";
    case ConstrainedRetreatState::kAwaitingStationaryProof: return "awaiting_stationary_proof";
    case ConstrainedRetreatState::kSucceeded: return "succeeded";
    case ConstrainedRetreatState::kManualReviewHold: return "manual_review_hold";
    case ConstrainedRetreatState::kPersistentFaultHold: return "persistent_fault_hold";
    case ConstrainedRetreatState::kAlignmentRequired: return "alignment_required";
  }
  return "unknown";
}

}  // namespace tjy_forklift_docking
