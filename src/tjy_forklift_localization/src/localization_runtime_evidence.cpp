#include "tjy_forklift_localization/localization_runtime_evidence.hpp"

#include <stdexcept>

namespace tjy_forklift_localization
{

LocalizationRuntimeEvidence::LocalizationRuntimeEvidence(
  LocalizationRuntimeEvidenceConfig config)
: config_(config)
{
  if (config_.maximum_age <= Clock::duration::zero()) {
    throw std::invalid_argument("localization runtime evidence lease must be positive");
  }
}

bool LocalizationRuntimeEvidence::observe_graph(
  bool exactly_one_cartographer, bool exactly_one_quality_node,
  TimePoint now) noexcept
{
  if (!accept_time(now)) {
    return false;
  }
  graph_seen_ = true;
  graph_received_at_ = now;
  cartographer_present_ = exactly_one_cartographer;
  quality_node_present_ = exactly_one_quality_node;
  return cartographer_present_ && quality_node_present_;
}

bool LocalizationRuntimeEvidence::observe_tracked_pose(
  bool valid, TimePoint now) noexcept
{
  if (!accept_time(now)) {
    return false;
  }
  tracked_pose_seen_ = true;
  tracked_pose_received_at_ = now;
  tracked_pose_valid_ = valid;
  return valid;
}

bool LocalizationRuntimeEvidence::observe_quality(
  bool motion_permitted, std::uint32_t issue_mask,
  std::uint64_t source_revision, TimePoint now) noexcept
{
  if (!accept_time(now) || source_revision == 0U) {
    fault_latched_ = true;
    return false;
  }
  if (quality_seen_ &&
    (source_revision < quality_revision_ ||
    (source_revision == quality_revision_ &&
    (motion_permitted != quality_motion_permitted_ ||
    issue_mask != quality_issue_mask_))))
  {
    fault_latched_ = true;
    return false;
  }
  quality_seen_ = true;
  quality_received_at_ = now;
  quality_revision_ = source_revision;
  quality_motion_permitted_ = motion_permitted;
  quality_issue_mask_ = issue_mask;
  quality_valid_ = motion_permitted && issue_mask == 0U;
  return quality_valid_;
}

bool LocalizationRuntimeEvidence::observe_tf(
  bool valid, bool source_fresh, TimePoint now) noexcept
{
  if (!accept_time(now)) {
    return false;
  }
  tf_seen_ = true;
  tf_received_at_ = now;
  tf_valid_ = valid;
  tf_source_fresh_ = source_fresh;
  return valid && source_fresh;
}

void LocalizationRuntimeEvidence::latch_fault() noexcept
{
  fault_latched_ = true;
}

LocalizationRuntimeEvidenceSnapshot LocalizationRuntimeEvidence::evaluate(
  TimePoint now, bool lifecycle_active) noexcept
{
  if (!accept_time(now)) {
    fault_latched_ = true;
  }

  const bool graph_fresh = fresh(
    graph_seen_, graph_received_at_, now, config_.maximum_age);
  const bool pose_fresh = fresh(
    tracked_pose_seen_, tracked_pose_received_at_, now, config_.maximum_age);
  const bool quality_fresh = fresh(
    quality_seen_, quality_received_at_, now, config_.maximum_age);
  const bool tf_receipt_fresh = fresh(
    tf_seen_, tf_received_at_, now, config_.maximum_age);

  std::uint32_t issues = kLocalizationRuntimeEvidenceNone;
  if (!lifecycle_active) {
    issues |= kLocalizationRuntimeLifecycleInactive;
  }
  if (!graph_seen_ || !graph_fresh || !cartographer_present_) {
    issues |= kLocalizationRuntimeCartographerMissing;
  }
  if (!graph_seen_ || !graph_fresh || !quality_node_present_) {
    issues |= kLocalizationRuntimeQualityNodeMissing;
  }
  if (!tracked_pose_seen_) {
    issues |= kLocalizationRuntimeTrackedPoseMissing;
  } else if (!pose_fresh) {
    issues |= kLocalizationRuntimeTrackedPoseStale;
  } else if (!tracked_pose_valid_) {
    issues |= kLocalizationRuntimeTrackedPoseInvalid;
  }
  if (!quality_seen_) {
    issues |= kLocalizationRuntimeQualityMissing;
  } else if (!quality_fresh) {
    issues |= kLocalizationRuntimeQualityStale;
  } else if (!quality_valid_) {
    issues |= kLocalizationRuntimeQualityInvalid;
  }
  if (!tf_seen_) {
    issues |= kLocalizationRuntimeTfMissing;
  } else if (!tf_receipt_fresh || !tf_source_fresh_) {
    issues |= kLocalizationRuntimeTfStale;
  } else if (!tf_valid_) {
    issues |= kLocalizationRuntimeTfInvalid;
  }
  if (fault_latched_) {
    issues |= kLocalizationRuntimeEvidenceFault;
  }

  LocalizationRuntimeEvidenceSnapshot next;
  next.ready = issues == kLocalizationRuntimeEvidenceNone;
  next.cartographer_present = graph_fresh && cartographer_present_;
  next.quality_node_present = graph_fresh && quality_node_present_;
  next.tracked_pose_fresh = pose_fresh && tracked_pose_valid_;
  next.quality_fresh = quality_fresh && quality_valid_;
  next.tf_fresh = tf_receipt_fresh && tf_valid_ && tf_source_fresh_;
  next.issue_mask = issues;
  next.revision = snapshot_.revision;
  if (next.ready != snapshot_.ready || next.issue_mask != snapshot_.issue_mask ||
    next.cartographer_present != snapshot_.cartographer_present ||
    next.quality_node_present != snapshot_.quality_node_present ||
    next.tracked_pose_fresh != snapshot_.tracked_pose_fresh ||
    next.quality_fresh != snapshot_.quality_fresh ||
    next.tf_fresh != snapshot_.tf_fresh)
  {
    ++next.revision;
  }
  snapshot_ = next;
  return snapshot_;
}

bool LocalizationRuntimeEvidence::accept_time(TimePoint now) noexcept
{
  if (time_seen_ && now < last_time_) {
    fault_latched_ = true;
    return false;
  }
  time_seen_ = true;
  last_time_ = now;
  return true;
}

bool LocalizationRuntimeEvidence::fresh(
  bool seen, TimePoint received_at, TimePoint now,
  Clock::duration maximum_age) noexcept
{
  return seen && now >= received_at && now - received_at < maximum_age;
}

}  // namespace tjy_forklift_localization
