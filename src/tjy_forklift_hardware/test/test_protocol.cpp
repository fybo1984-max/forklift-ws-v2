#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <variant>

#include "tjy_forklift_hardware/protocol.hpp"

namespace hw = tjy_forklift_hardware;

namespace
{

hw::ProtocolCalibration calibration()
{
  return {
    0.3 / 27.84 * 2.0 * 3.1415 / 60.0 * 0.115,
    55442,
    41455.77777,
    19982,
    0.096,
    0.255 / 4571.0};
}

TEST(ProtocolFrame, RejectsNonClassicFrames)
{
  EXPECT_THROW(hw::make_frame(0x800, {}), std::invalid_argument);
  EXPECT_THROW(
    hw::make_frame(0x123, {0, 1, 2, 3, 4, 5, 6, 7, 8}), std::invalid_argument);
}

TEST(Feedback, DecodesSignedTractionAndUnsignedFaultLittleEndian)
{
  const auto traction = hw::decode_feedback(
    hw::make_frame(0x188, {0x9C, 0xFF, 0, 0, 0, 0, 0, 0}), calibration());
  ASSERT_TRUE(traction.has_value());
  const auto speed = std::get<hw::TractionFeedback>(*traction);
  EXPECT_EQ(speed.rpm, -100);
  EXPECT_LT(speed.speed_mps, 0.0);

  const auto fault = hw::decode_feedback(
    hw::make_frame(0x288, {0x34, 0x12, 0, 0, 0, 0, 0, 0}), calibration());
  const auto fault_value = std::get<hw::ControllerFaultFeedback>(*fault);
  EXPECT_EQ(fault_value.code, 0x1234);
  EXPECT_TRUE(fault_value.active);

  const auto zero_fault_with_status = hw::decode_feedback(
    hw::make_frame(0x288, {0, 0, 0, 0x1E, 0x64, 0, 0, 0x31}), calibration());
  const auto zero_fault = std::get<hw::ControllerFaultFeedback>(*zero_fault_with_status);
  EXPECT_EQ(zero_fault.code, 0);
  EXPECT_FALSE(zero_fault.active);
}

TEST(Feedback, AppliesInstalledTractionPolarityWithoutChangingRawRpm)
{
  auto installed = calibration();
  installed.traction_feedback_direction_sign = -1;
  const auto decoded = hw::decode_feedback(
    hw::make_frame(0x188, {0x9C, 0xFF, 0, 0, 0, 0, 0, 0}), installed);
  ASSERT_TRUE(decoded.has_value());
  const auto traction = std::get<hw::TractionFeedback>(*decoded);
  EXPECT_EQ(traction.rpm, -100);
  EXPECT_GT(traction.speed_mps, 0.0);
}

TEST(Feedback, DecodesSteeringBytesTwoThroughFive)
{
  const auto decoded = hw::decode_feedback(
    hw::make_frame(0x18F, {0, 0, 0x60, 0x79, 0xFE, 0xFF, 0}), calibration());
  const auto steering = std::get<hw::SteeringFeedback>(*decoded);
  EXPECT_EQ(steering.encoder_raw, -100000);
  EXPECT_LT(steering.angle_deg, 0.0);
  EXPECT_FALSE(steering.in_documented_gap);
}

TEST(Feedback, PreservesSteeringZeroAndDocumentedGap)
{
  bool gap = false;
  EXPECT_DOUBLE_EQ(hw::steering_raw_to_angle_deg(55442, calibration(), &gap), 0.0);
  EXPECT_FALSE(gap);
  EXPECT_GT(hw::steering_raw_to_angle_deg(55444, calibration(), &gap), 0.0);
  EXPECT_TRUE(gap);
}

TEST(Feedback, DecodesCalibratedHeightPdoAndServiceResponse)
{
  const auto pdo = hw::decode_feedback(
    hw::make_frame(0x1A0, {0x0E, 0x4E, 0, 0, 0, 0}), calibration());
  const auto pdo_height = std::get<hw::ForkHeightFeedback>(*pdo);
  EXPECT_EQ(pdo_height.encoder_raw, 19982);
  EXPECT_DOUBLE_EQ(pdo_height.height_m, 0.096);
  EXPECT_TRUE(pdo_height.from_periodic_pdo);

  const auto response = hw::decode_feedback(
    hw::make_frame(0x5A0, {0x43, 0x04, 0x60, 0x00, 0x0E, 0x4E, 0, 0}), calibration());
  const auto response_height = std::get<hw::ForkHeightFeedback>(*response);
  EXPECT_TRUE(response_height.service_data_header_valid);
  EXPECT_FALSE(response_height.from_periodic_pdo);

  const auto invalid_response = hw::decode_feedback(
    hw::make_frame(0x5A0, {0x42, 0x04, 0x60, 0x00, 0x0E, 0x4E, 0, 0}), calibration());
  EXPECT_FALSE(std::get<hw::ForkHeightFeedback>(*invalid_response).service_data_header_valid);
}

TEST(Feedback, DecodesObservedBatteryStatusAndPreserves080Ambiguity)
{
  const auto battery = hw::decode_feedback(
    hw::make_frame(0x115, {0, 0, 0, 0, 200, 65, 0, 0}), calibration());
  const auto battery_value = std::get<hw::BatteryFeedback>(*battery);
  EXPECT_DOUBLE_EQ(battery_value.state_of_charge_percent, 80.0);
  EXPECT_EQ(battery_value.maximum_temperature_c, 25);

  const auto heartbeat = hw::decode_feedback(hw::make_frame(0x080, {}), calibration());
  EXPECT_EQ(std::get<hw::SteeringHeartbeat>(*heartbeat).dlc, 0);
}

TEST(Feedback, ShortKnownFramesFailVisiblyAndUnknownIdsRemainUnknown)
{
  EXPECT_THROW(
    hw::decode_feedback(hw::make_frame(0x18F, {0, 0}), calibration()),
    std::invalid_argument);
  EXPECT_THROW(
    hw::decode_feedback(hw::make_frame(0x188, {0, 0}), calibration()),
    std::invalid_argument);
  EXPECT_THROW(
    hw::decode_feedback(hw::make_frame(0x080, {0}), calibration()),
    std::invalid_argument);
  EXPECT_FALSE(hw::decode_feedback(hw::make_frame(0x123, {}), calibration()).has_value());
  hw::CanFrame invalid_id;
  invalid_id.id = 0x800;
  EXPECT_THROW(hw::decode_feedback(invalid_id, calibration()), std::invalid_argument);
  hw::CanFrame invalid_dlc;
  invalid_dlc.id = 0x188;
  invalid_dlc.dlc = 9;
  EXPECT_THROW(hw::decode_feedback(invalid_dlc, calibration()), std::invalid_argument);
}

TEST(CommandFixture, StopHeartbeatMatchesVerifiedWireBytes)
{
  const auto group = hw::build_drive_lift_group(hw::DriveLiftAction::kStop, 0);
  EXPECT_EQ(group[0], hw::make_frame(0x080, {}));
  EXPECT_EQ(group[1], hw::make_frame(0x308, {0, 0, 0, 0, 0, 0, 0, 0}));
  EXPECT_EQ(group[2], hw::make_frame(0x208, {0, 0, 0x13, 0, 0, 0, 0, 0}));
}

TEST(CommandFixture, DirectionAndLiftFieldsMatchVerifiedWireBytes)
{
  const auto forward = hw::build_drive_lift_group(hw::DriveLiftAction::kForward, 0x1234);
  EXPECT_EQ(forward[2], hw::make_frame(0x208, {0x34, 0x12, 0x47, 0, 0, 0, 0, 0}));
  const auto reverse = hw::build_drive_lift_group(hw::DriveLiftAction::kReverse, 1);
  EXPECT_EQ(reverse[2], hw::make_frame(0x208, {1, 0, 0x87, 0, 0, 0, 0, 0}));
  const auto lift = hw::build_drive_lift_group(hw::DriveLiftAction::kLiftUp, 0x99);
  EXPECT_EQ(lift[1], hw::make_frame(0x308, {0x99, 0, 0, 0, 0, 0, 0, 0}));
  const auto lower = hw::build_drive_lift_group(hw::DriveLiftAction::kLiftDown, 0x20);
  EXPECT_EQ(lower[2], hw::make_frame(0x208, {0, 0, 0x13, 0, 0, 0x20, 0, 0}));
  EXPECT_THROW(
    hw::build_drive_lift_group(hw::DriveLiftAction::kLiftUp, 0x100),
    std::invalid_argument);
  EXPECT_THROW(
    hw::build_drive_lift_group(hw::DriveLiftAction::kLiftDown, 0x100),
    std::invalid_argument);
  EXPECT_THROW(
    hw::build_drive_lift_group(static_cast<hw::DriveLiftAction>(255), 0),
    std::invalid_argument);
}

TEST(CommandFixture, SteeringStartupAndHeightFramesAreExact)
{
  EXPECT_EQ(
    hw::build_steering_target(-1),
    hw::make_frame(0x20F, {0xFF, 0xFF, 0xFF, 0xFF, 0x01, 0x3F, 0x10}));
  EXPECT_EQ(hw::build_fault_clear(), hw::make_frame(0x000, {0x81, 0x00}));
  EXPECT_EQ(hw::build_contactor_close(), hw::make_frame(0x000, {0x01, 0x00}));
  EXPECT_EQ(
    hw::build_height_query(),
    hw::make_frame(0x620, {0x40, 0x04, 0x60, 0, 0, 0, 0, 0}));
}

TEST(CommandFixture, SteeringEndpointsUseConfiguredCalibration)
{
  EXPECT_EQ(hw::steering_angle_deg_to_raw(90.0, calibration()), 3786462);
  EXPECT_EQ(hw::steering_angle_deg_to_raw(-90.0, calibration()), -3675578);
  EXPECT_EQ(hw::steering_angle_deg_to_raw(-0.1, calibration()), 55442);
  EXPECT_EQ(hw::steering_angle_deg_to_raw(-1.0, calibration()), -1);
}

}  // namespace
