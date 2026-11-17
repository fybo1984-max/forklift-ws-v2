#include "tjy_forklift_hardware/role_verifier.hpp"

#include <algorithm>

namespace tjy_forklift_hardware
{
namespace
{

bool is_standard(const CandumpRecord & record, std::uint32_t id, std::uint8_t dlc)
{
  return record.kind == FrameKind::kClassicData &&
         record.identifier_format == IdentifierFormat::kStandard &&
         record.id == id && record.dlc == dlc;
}

bool is_extended(const CandumpRecord & record, std::uint32_t id, std::uint8_t dlc)
{
  return record.kind == FrameKind::kClassicData &&
         record.identifier_format == IdentifierFormat::kExtended &&
         record.id == id && record.dlc == dlc;
}

bool is_steering_fingerprint_id(const CandumpRecord & record)
{
  return record.identifier_format == IdentifierFormat::kStandard &&
         (record.id == 0x1A0U || record.id == 0x709U);
}

bool is_drive_fingerprint_id(const CandumpRecord & record)
{
  if (record.identifier_format == IdentifierFormat::kExtended) {
    return record.id == 0x18FFA2F4U || record.id == 0x18FFA4F4U ||
           record.id == 0x18FFA5F4U;
  }
  return record.id == 0x260U || record.id == 0x708U || record.id == 0x111U ||
         record.id == 0x115U || record.id == 0x1A1U;
}

void append_blockers(
  std::vector<std::string> & target, const std::string & prefix,
  const std::vector<std::string> & source)
{
  for (const auto & blocker : source) {
    target.push_back(prefix + blocker);
  }
}

}  // namespace

CaptureRoleAnalysis analyze_passive_role(const CandumpCapture & capture)
{
  CaptureRoleAnalysis result;
  bool steering_height = false;
  bool steering_canopen = false;
  bool drive_extended = false;
  bool drive_standard = false;
  bool steering_fingerprint_observed = false;
  bool drive_fingerprint_observed = false;
  bool invalid_fingerprint_shape = false;

  for (const auto & record : capture.records) {
    if (record.direction == FrameDirection::kReceive) {
      ++result.receive_count;
    } else if (record.direction == FrameDirection::kTransmit) {
      ++result.transmit_count;
    } else {
      ++result.unknown_direction_count;
    }
    if (record.kind != FrameKind::kClassicData) {
      ++result.non_data_count;
    }
    if (record.kind == FrameKind::kError) {
      ++result.error_frame_count;
    } else if (record.kind == FrameKind::kRemoteRequest) {
      ++result.remote_request_count;
    } else if (record.kind == FrameKind::kCanFd) {
      ++result.can_fd_count;
    }
    if (record.identifier_format == IdentifierFormat::kStandard && record.id == 0x080U) {
      ++result.ambiguous_080_count;
    }

    // Only explicit RX Classic CAN records may establish a passive role.
    if (record.direction != FrameDirection::kReceive ||
      record.kind != FrameKind::kClassicData)
    {
      continue;
    }
    if (is_steering_fingerprint_id(record) &&
      !is_standard(record, record.id, record.id == 0x1A0U ? 6U : 1U))
    {
      invalid_fingerprint_shape = true;
    }
    steering_fingerprint_observed = steering_fingerprint_observed ||
      is_steering_fingerprint_id(record);
    if (is_drive_fingerprint_id(record)) {
      drive_fingerprint_observed = true;
      const bool valid = record.identifier_format == IdentifierFormat::kExtended ?
        record.dlc == 8U :
        record.dlc == (record.id == 0x708U ? 1U : 8U);
      if (!valid) {
        invalid_fingerprint_shape = true;
      }
    }
    steering_height = steering_height || is_standard(record, 0x1A0U, 6U);
    steering_canopen = steering_canopen || is_standard(record, 0x709U, 1U);
    drive_extended = drive_extended || is_extended(record, 0x18FFA2F4U, 8U) ||
      is_extended(record, 0x18FFA4F4U, 8U) || is_extended(record, 0x18FFA5F4U, 8U);
    drive_standard = drive_standard || is_standard(record, 0x260U, 8U);
  }

  const bool steering_signature = steering_height && steering_canopen;
  const bool drive_signature = drive_extended && drive_standard;
  if (steering_fingerprint_observed && drive_fingerprint_observed) {
    result.candidate = PassiveRoleCandidate::kMixed;
  } else if (steering_signature) {
    result.candidate = PassiveRoleCandidate::kSteering;
  } else if (drive_signature) {
    result.candidate = PassiveRoleCandidate::kDriveLift;
  }

  if (result.transmit_count != 0U) {
    result.blockers.emplace_back("transmit_frames_present");
  }
  if (result.unknown_direction_count != 0U) {
    result.blockers.emplace_back("frame_direction_unknown");
  }
  if (result.error_frame_count != 0U) {
    result.blockers.emplace_back("error_frames_present");
  }
  if (result.remote_request_count != 0U) {
    result.blockers.emplace_back("remote_request_frames_present");
  }
  if (result.can_fd_count != 0U) {
    result.blockers.emplace_back("can_fd_frames_present");
  }
  if (invalid_fingerprint_shape) {
    result.blockers.emplace_back("fingerprint_dlc_mismatch");
    result.candidate = PassiveRoleCandidate::kInsufficient;
  }
  return result;
}

DualRoleVerification verify_dual_passive_roles(
  const CandumpCapture & steering_capture,
  const CandumpCapture & drive_lift_capture)
{
  DualRoleVerification result;
  result.steering = analyze_passive_role(steering_capture);
  result.drive_lift = analyze_passive_role(drive_lift_capture);
  if (steering_capture.source_name == drive_lift_capture.source_name) {
    result.blockers.emplace_back("capture_paths_not_distinct");
  }
  if (steering_capture.interface_name == drive_lift_capture.interface_name) {
    result.blockers.emplace_back("capture_interfaces_not_distinct");
  }
  append_blockers(result.blockers, "steering_", result.steering.blockers);
  append_blockers(result.blockers, "drive_lift_", result.drive_lift.blockers);

  if (result.steering.candidate != PassiveRoleCandidate::kSteering) {
    result.blockers.emplace_back(
      result.steering.candidate == PassiveRoleCandidate::kDriveLift ?
      "steering_capture_roles_swapped" : "steering_signature_not_verified");
  }
  if (result.drive_lift.candidate != PassiveRoleCandidate::kDriveLift) {
    result.blockers.emplace_back(
      result.drive_lift.candidate == PassiveRoleCandidate::kSteering ?
      "drive_lift_capture_roles_swapped" : "drive_lift_signature_not_verified");
  }
  result.verified = result.blockers.empty();
  return result;
}

std::string passive_role_name(PassiveRoleCandidate candidate)
{
  switch (candidate) {
    case PassiveRoleCandidate::kSteering:
      return "steering";
    case PassiveRoleCandidate::kDriveLift:
      return "drive_lift";
    case PassiveRoleCandidate::kMixed:
      return "mixed";
    case PassiveRoleCandidate::kInsufficient:
      return "insufficient";
  }
  return "invalid";
}

}  // namespace tjy_forklift_hardware
