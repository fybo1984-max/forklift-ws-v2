#include "tjy_forklift_navigation/navigation_runtime_evidence.hpp"

#include <stdexcept>

namespace tjy_forklift_navigation
{

NavigationRuntimeEvidence::NavigationRuntimeEvidence(
  NavigationRuntimeEvidenceConfig config)
: config_(config)
{
  if (config_.maximum_age <= Clock::duration::zero() ||
    config_.required_mask == 0U ||
    (config_.required_mask & ~kNavigationRuntimeAllMask) != 0U ||
    (config_.required_mask & kNavigationRuntimeIntentMask) == 0U)
  {
    throw std::invalid_argument("navigation runtime evidence lease must be positive");
  }
  const bool keepout_children_required =
    (config_.required_mask & kNavigationRuntimeKeepoutMask) ==
    kNavigationRuntimeKeepoutMask;
  if (config_.keepout_status_required != keepout_children_required) {
    throw std::invalid_argument(
            "navigation keepout status requirement must match keepout lifecycle children");
  }
}

bool NavigationRuntimeEvidence::observe_graph(
  std::uint32_t exact_identity_mask, TimePoint now) noexcept
{
  if (!accept_time(now)) {
    return false;
  }
  if ((exact_identity_mask & ~config_.required_mask) != 0U) {
    fault_latched_ = true;
    return false;
  }
  graph_seen_ = true;
  graph_mask_ = exact_identity_mask;
  graph_received_at_ = now;
  return graph_mask_ == config_.required_mask;
}

bool NavigationRuntimeEvidence::observe_child_states(
  std::uint32_t active_mask, std::uint64_t round_revision,
  TimePoint now) noexcept
{
  if (!accept_time(now) || round_revision == 0U ||
    (active_mask & ~config_.required_mask) != 0U)
  {
    fault_latched_ = true;
    return false;
  }
  if (state_seen_ && round_revision < state_round_revision_) {
    fault_latched_ = true;
    return false;
  }
  if (state_seen_ && round_revision == state_round_revision_) {
    if (active_mask != active_mask_) {
      fault_latched_ = true;
      return false;
    }
    state_received_at_ = now;
    return !activation_order_fault_ &&
           active_mask_ == config_.required_mask;
  }

  const bool intent_active = (active_mask & kNavigationRuntimeIntentMask) != 0U;
  const auto upstream_required = config_.required_mask & ~kNavigationRuntimeIntentMask;
  const bool upstream_active =
    (active_mask & upstream_required) == upstream_required;
  // GetState是周期轮询，可能看不到LifecycleManager逐个激活节点的短暂中间态。
  // 当前完整轮次中intent与全部上游同时ACTIVE即可证明拓扑就绪；只要intent
  // ACTIVE时任一上游缺失，仍立即锁存激活顺序故障。
  if (intent_active && !upstream_active) {
    activation_order_fault_ = true;
  }
  state_seen_ = true;
  active_mask_ = active_mask;
  state_round_revision_ = round_revision;
  state_received_at_ = now;
  return !activation_order_fault_ &&
         active_mask_ == config_.required_mask;
}

bool NavigationRuntimeEvidence::observe_odometry_status(
  bool valid, std::uint32_t reason_mask, std::uint64_t status_revision,
  std::uint64_t source_feedback_revision,
  std::uint64_t source_health_revision, TimePoint now) noexcept
{
  if (!accept_time(now) || status_revision == 0U ||
    valid != (reason_mask == 0U) ||
    (valid && (source_feedback_revision == 0U || source_health_revision == 0U)))
  {
    fault_latched_ = true;
    return false;
  }
  if (odometry_seen_ &&
    (status_revision < odometry_status_revision_ ||
    source_feedback_revision < source_feedback_revision_ ||
    source_health_revision < source_health_revision_))
  {
    fault_latched_ = true;
    return false;
  }
  if (odometry_seen_ && status_revision == odometry_status_revision_ &&
    (valid != odometry_valid_ || reason_mask != odometry_reason_mask_ ||
    source_feedback_revision != source_feedback_revision_ ||
    source_health_revision != source_health_revision_))
  {
    fault_latched_ = true;
    return false;
  }

  odometry_seen_ = true;
  odometry_valid_ = valid;
  odometry_reason_mask_ = reason_mask;
  odometry_status_revision_ = status_revision;
  source_feedback_revision_ = source_feedback_revision;
  source_health_revision_ = source_health_revision;
  odometry_received_at_ = now;
  return valid;
}

bool NavigationRuntimeEvidence::observe_keepout_status(
  bool ready, std::uint32_t issue_mask, std::uint64_t task_epoch,
  std::uint64_t mission_revision, std::uint64_t mask_revision,
  TimePoint now) noexcept
{
  if (!config_.keepout_status_required) {
    return false;
  }
  const bool ready_identity_invalid = ready &&
    (task_epoch == 0U || mask_revision == 0U);
  const bool durable_identity_regressed = keepout_status_seen_ &&
    task_epoch != 0U && keepout_task_epoch_ != 0U &&
    (task_epoch < keepout_task_epoch_ ||
    (task_epoch == keepout_task_epoch_ &&
    mission_revision < keepout_mission_revision_));
  if (!accept_time(now) || ready != (issue_mask == 0U) ||
    ready_identity_invalid || durable_identity_regressed)
  {
    fault_latched_ = true;
    return false;
  }
  // 配置期尚无Mission事实、或mask正在重建，都只是可恢复PARK等待。mask_revision
  // 是Navigation进程内计数，节点重启后允许归零；只有持久任务身份倒退才锁故障。
  keepout_status_seen_ = true;
  keepout_status_ready_ = ready;
  keepout_issue_mask_ = issue_mask;
  // 子节点重启时可短暂发布零身份的未就绪状态；它不能擦除本聚合进程
  // 已见的持久任务高水位，否则旧任务回执可能在重启窗口后被误接纳。
  if (task_epoch != 0U) {
    keepout_task_epoch_ = task_epoch;
    keepout_mission_revision_ = mission_revision;
  }
  keepout_status_received_at_ = now;
  return ready;
}

void NavigationRuntimeEvidence::latch_fault() noexcept
{
  fault_latched_ = true;
}

NavigationRuntimeEvidenceSnapshot NavigationRuntimeEvidence::evaluate(
  TimePoint now, bool lifecycle_active) noexcept
{
  if (!accept_time(now)) {
    fault_latched_ = true;
  }
  const bool graph_fresh = fresh(
    graph_seen_, graph_received_at_, now, config_.maximum_age);
  const bool state_fresh = fresh(
    state_seen_, state_received_at_, now, config_.maximum_age);
  const bool odometry_fresh = fresh(
    odometry_seen_, odometry_received_at_, now, config_.maximum_age);
  const bool keepout_status_fresh = fresh(
    keepout_status_seen_, keepout_status_received_at_, now, config_.maximum_age);

  std::uint32_t issues = kNavigationRuntimeEvidenceNone;
  if (!lifecycle_active) {
    issues |= kNavigationRuntimeLifecycleInactive;
  }
  if (!graph_seen_ || !graph_fresh || graph_mask_ != config_.required_mask) {
    issues |= kNavigationRuntimeGraphMissing;
  }
  if (!state_seen_) {
    issues |= kNavigationRuntimeStateMissing;
  } else if (!state_fresh) {
    issues |= kNavigationRuntimeStateStale;
  } else if (active_mask_ != config_.required_mask) {
    issues |= kNavigationRuntimeChildInactive;
  }
  if (!odometry_seen_) {
    issues |= kNavigationRuntimeOdometryMissing;
  } else if (!odometry_fresh) {
    issues |= kNavigationRuntimeOdometryStale;
  } else if (!odometry_valid_) {
    issues |= kNavigationRuntimeOdometryInvalid;
  }
  if (config_.keepout_status_required) {
    if (!keepout_status_seen_) {
      issues |= kNavigationRuntimeKeepoutStatusMissing;
    } else if (!keepout_status_fresh) {
      issues |= kNavigationRuntimeKeepoutStatusStale;
    } else if (!keepout_status_ready_ || keepout_issue_mask_ != 0U) {
      issues |= kNavigationRuntimeKeepoutStatusNotReady;
    }
  }
  if (activation_order_fault_) {
    issues |= kNavigationRuntimeActivationOrder;
  }
  if (fault_latched_) {
    issues |= kNavigationRuntimeEvidenceFault;
  }

  NavigationRuntimeEvidenceSnapshot next;
  next.ready = issues == kNavigationRuntimeEvidenceNone;
  next.graph_mask = graph_fresh ? graph_mask_ : 0U;
  next.active_mask = state_fresh ? active_mask_ : 0U;
  next.required_mask = config_.required_mask;
  next.odometry_fresh = odometry_fresh && odometry_valid_;
  next.keepout_status_fresh = !config_.keepout_status_required ||
    (keepout_status_fresh && keepout_status_ready_);
  next.issue_mask = issues;
  next.revision = snapshot_.revision;
  if (next.ready != snapshot_.ready || next.graph_mask != snapshot_.graph_mask ||
    next.active_mask != snapshot_.active_mask ||
    next.required_mask != snapshot_.required_mask ||
    next.odometry_fresh != snapshot_.odometry_fresh ||
    next.keepout_status_fresh != snapshot_.keepout_status_fresh ||
    next.issue_mask != snapshot_.issue_mask)
  {
    ++next.revision;
  }
  snapshot_ = next;
  return snapshot_;
}

bool NavigationRuntimeEvidence::accept_time(TimePoint now) noexcept
{
  if (time_seen_ && now < last_time_) {
    fault_latched_ = true;
    return false;
  }
  time_seen_ = true;
  last_time_ = now;
  return true;
}

bool NavigationRuntimeEvidence::fresh(
  bool seen, TimePoint received_at, TimePoint now,
  Clock::duration maximum_age) noexcept
{
  return seen && now >= received_at && now - received_at < maximum_age;
}

}  // namespace tjy_forklift_navigation
