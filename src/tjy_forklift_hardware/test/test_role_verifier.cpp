#include <gtest/gtest.h>

#include <algorithm>
#include <sstream>
#include <string>

#include "tjy_forklift_hardware/candump.hpp"
#include "tjy_forklift_hardware/role_verifier.hpp"

namespace hw = tjy_forklift_hardware;

namespace
{

hw::CandumpCapture capture(const std::string & text, const std::string & name)
{
  std::istringstream stream(text);
  return hw::parse_candump_stream(stream, name);
}

const std::string kSteering =
  "(1.0) can_steering RX - - 1A0 [6] 16 4E 00 00 00 00\n"
  "(1.1) can_steering RX - - 709 [1] 05\n";
const std::string kDrive =
  "(1.0) can_drive_lift RX - - 18FFA2F4 [8] 09 01 D6 0F 5E FF 0B 00\n"
  "(1.1) can_drive_lift RX - - 260 [8] 00 00 00 00 00 5E 9A 01\n";

TEST(RoleVerifier, AcceptsTwoDistinctPassiveFingerprints)
{
  const auto result = hw::verify_dual_passive_roles(
    capture(kSteering, "steering.log"), capture(kDrive, "drive.log"));
  EXPECT_TRUE(result.verified);
  EXPECT_TRUE(result.blockers.empty());
}

TEST(RoleVerifier, DetectsSwappedAndMixedRoles)
{
  auto swapped = hw::verify_dual_passive_roles(
    capture(kDrive, "steering.log"), capture(kSteering, "drive.log"));
  EXPECT_FALSE(swapped.verified);
  EXPECT_NE(
    std::find(swapped.blockers.begin(), swapped.blockers.end(),
      "steering_capture_roles_swapped"), swapped.blockers.end());

  const std::string mixed_text =
    "(1.0) can_mixed RX - - 1A0 [6] 16 4E 00 00 00 00\n"
    "(1.1) can_mixed RX - - 709 [1] 05\n"
    "(1.2) can_mixed RX - - 18FFA2F4 [8] 09 01 D6 0F 5E FF 0B 00\n"
    "(1.3) can_mixed RX - - 260 [8] 00 00 00 00 00 5E 9A 01\n";
  const auto analysis = hw::analyze_passive_role(capture(mixed_text, "mixed.log"));
  EXPECT_EQ(analysis.candidate, hw::PassiveRoleCandidate::kMixed);

  const std::string partial_opposing = kSteering +
    "(1.2) can_steering RX - - 260 [8] 00 00 00 00 00 5E 9A 01\n";
  const auto partial = hw::analyze_passive_role(
    capture(partial_opposing, "partial_mixed.log"));
  EXPECT_EQ(partial.candidate, hw::PassiveRoleCandidate::kMixed);
}

TEST(RoleVerifier, UnknownDirectionAndTransmitEchoNeverProvePassiveRole)
{
  const std::string unknown =
    "(1.0) can_steering 1A0#164E00000000\n"
    "(1.1) can_steering 709#05\n";
  auto unknown_result = hw::verify_dual_passive_roles(
    capture(unknown, "unknown.log"), capture(kDrive, "drive.log"));
  EXPECT_FALSE(unknown_result.verified);

  const std::string with_tx = kSteering +
    "(1.2) can_steering TX - - 080 [0] \n";
  auto tx_result = hw::verify_dual_passive_roles(
    capture(with_tx, "tx.log"), capture(kDrive, "drive.log"));
  EXPECT_FALSE(tx_result.verified);
  EXPECT_EQ(tx_result.steering.transmit_count, 1U);
}

TEST(RoleVerifier, Ambiguous080HasNoRoleWeight)
{
  const std::string only_080 = "(1.0) can_steering RX - - 080 [0] \n";
  const auto analysis = hw::analyze_passive_role(capture(only_080, "080.log"));
  EXPECT_EQ(analysis.candidate, hw::PassiveRoleCandidate::kInsufficient);
  EXPECT_EQ(analysis.ambiguous_080_count, 1U);
}

TEST(RoleVerifier, MissingOrWrongDlcFingerprintFailsClosed)
{
  const std::string wrong =
    "(1.0) can_steering RX - - 1A0 [8] 00 00 00 00 00 00 00 00\n"
    "(1.1) can_steering RX - - 709 [1] 05\n";
  const auto result = hw::verify_dual_passive_roles(
    capture(wrong, "wrong.log"), capture(kDrive, "drive.log"));
  EXPECT_FALSE(result.verified);
  EXPECT_NE(
    std::find(result.steering.blockers.begin(), result.steering.blockers.end(),
      "fingerprint_dlc_mismatch"), result.steering.blockers.end());
}

TEST(RoleVerifier, RequiresDistinctCaptureSourcesAndInterfaces)
{
  auto same_source = hw::verify_dual_passive_roles(
    capture(kSteering, "same.log"), capture(kDrive, "same.log"));
  EXPECT_FALSE(same_source.verified);
  EXPECT_NE(
    std::find(same_source.blockers.begin(), same_source.blockers.end(),
      "capture_paths_not_distinct"), same_source.blockers.end());

  std::string same_interface_drive = kDrive;
  const std::string from = "can_drive_lift";
  const std::string to = "can_steering";
  for (auto position = same_interface_drive.find(from);
    position != std::string::npos;
    position = same_interface_drive.find(from, position + to.size()))
  {
    same_interface_drive.replace(position, from.size(), to);
  }
  auto same_interface = hw::verify_dual_passive_roles(
    capture(kSteering, "steering.log"), capture(same_interface_drive, "drive.log"));
  EXPECT_FALSE(same_interface.verified);
  EXPECT_NE(
    std::find(same_interface.blockers.begin(), same_interface.blockers.end(),
      "capture_interfaces_not_distinct"), same_interface.blockers.end());
}

TEST(RoleVerifier, ErrorRemoteAndFdFramesBlockPassiveAcceptance)
{
  for (const std::string extra : {
      "(1.2) can_steering 20000004#0000000000000000\n",
      "(1.2) can_steering 123#R8\n",
      "(1.2) can_steering 123##100\n"})
  {
    const auto result = hw::verify_dual_passive_roles(
      capture(kSteering + extra, "bad.log"), capture(kDrive, "drive.log"));
    EXPECT_FALSE(result.verified);
    EXPECT_GT(result.steering.non_data_count, 0U);
  }
}

TEST(RoleVerifier, ReportsErrorFramesAsBusHealthBlocker)
{
  const std::string with_error = kDrive +
    "(1.2) can_drive_lift RX - - 20000288 [8] "
    "00 00 02 00 00 00 00 01 ERRORFRAME\n";
  const auto result = hw::verify_dual_passive_roles(
    capture(kSteering, "steering.log"), capture(with_error, "drive.log"));
  EXPECT_FALSE(result.verified);
  EXPECT_EQ(result.drive_lift.error_frame_count, 1U);
  EXPECT_NE(
    std::find(result.blockers.begin(), result.blockers.end(),
      "drive_lift_error_frames_present"), result.blockers.end());
}

}  // namespace
