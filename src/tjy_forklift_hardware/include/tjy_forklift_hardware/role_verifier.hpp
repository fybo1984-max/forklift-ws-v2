#ifndef TJY_FORKLIFT_HARDWARE__ROLE_VERIFIER_HPP_
#define TJY_FORKLIFT_HARDWARE__ROLE_VERIFIER_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include "tjy_forklift_hardware/candump.hpp"

namespace tjy_forklift_hardware
{

enum class PassiveRoleCandidate {kSteering, kDriveLift, kMixed, kInsufficient};

struct CaptureRoleAnalysis
{
  PassiveRoleCandidate candidate{PassiveRoleCandidate::kInsufficient};
  std::size_t receive_count{};
  std::size_t transmit_count{};
  std::size_t unknown_direction_count{};
  std::size_t ambiguous_080_count{};
  std::size_t non_data_count{};
  std::size_t error_frame_count{};
  std::size_t remote_request_count{};
  std::size_t can_fd_count{};
  std::vector<std::string> blockers;
};

struct DualRoleVerification
{
  bool verified{};
  CaptureRoleAnalysis steering;
  CaptureRoleAnalysis drive_lift;
  std::vector<std::string> blockers;
};

CaptureRoleAnalysis analyze_passive_role(const CandumpCapture & capture);
DualRoleVerification verify_dual_passive_roles(
  const CandumpCapture & steering_capture,
  const CandumpCapture & drive_lift_capture);
std::string passive_role_name(PassiveRoleCandidate candidate);

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__ROLE_VERIFIER_HPP_
