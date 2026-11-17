#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "tjy_forklift_hardware/command_encoder.hpp"

namespace hw = tjy_forklift_hardware;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kSpeedPerDemand = 0.0001297674209770115;

hw::CommandEncoderConfig config()
{
  hw::CommandEncoderConfig value;
  value.effective_wheelbase_m = 0.875911;
  value.normal_steering_limit_rad = 45.0 * kPi / 180.0;
  value.docking_pivot_limit_rad = kPi / 2.0;
  value.wheel_speed_limit_mps = 0.30;
  value.minimum_nonzero_traction_demand = 200;
  value.maximum_traction_demand = 2000;
  value.steering_raw_min = -3675578;
  value.steering_raw_max = 3786462;
  value.protocol = {
    kSpeedPerDemand, 55442, 41455.77777, 19982, 0.096,
    0.00005578647998249836};
  return value;
}

}  // namespace

TEST(CommandEncoder, EncodesVerifiedStraightDemandInBothDirections)
{
  const hw::CommandEncoder encoder(config());
  const auto forward = encoder.encode_base_motion({600.0 * kSpeedPerDemand, 0.0});
  ASSERT_EQ(forward.status, hw::CommandEncodingStatus::kEncoded);
  EXPECT_EQ(forward.drive_action, hw::DriveLiftAction::kForward);
  EXPECT_EQ(forward.traction_demand, 600U);
  ASSERT_TRUE(forward.steering_target_raw.has_value());
  EXPECT_EQ(*forward.steering_target_raw, 55442);
  EXPECT_DOUBLE_EQ(forward.realized_linear_x_mps, 600.0 * kSpeedPerDemand);

  const auto reverse = encoder.encode_base_motion({-600.0 * kSpeedPerDemand, 0.0});
  ASSERT_EQ(reverse.status, hw::CommandEncodingStatus::kEncoded);
  EXPECT_EQ(reverse.drive_action, hw::DriveLiftAction::kReverse);
  EXPECT_EQ(reverse.traction_demand, 600U);
  EXPECT_DOUBLE_EQ(reverse.realized_linear_x_mps, -600.0 * kSpeedPerDemand);
}

TEST(CommandEncoder, ReverseYawSignNaturallySelectsTheCorrectSteeringSide)
{
  const hw::CommandEncoder encoder(config());
  const double linear = -0.04;
  const double angular_for_left_wheel =
    linear * std::tan(10.0 * kPi / 180.0) / config().effective_wheelbase_m;
  const auto left = encoder.encode_base_motion({linear, angular_for_left_wheel});
  ASSERT_EQ(left.status, hw::CommandEncodingStatus::kEncoded);
  EXPECT_GT(*left.steering_target_raw, 55445);
  EXPECT_NEAR(left.encoded_steering_angle_rad, 10.0 * kPi / 180.0, 1.0e-5);
  EXPECT_LT(left.realized_angular_z_rad_s, 0.0);

  const auto right = encoder.encode_base_motion({linear, -angular_for_left_wheel});
  ASSERT_EQ(right.status, hw::CommandEncodingStatus::kEncoded);
  EXPECT_LT(*right.steering_target_raw, 0);
  EXPECT_NEAR(right.encoded_steering_angle_rad, -10.0 * kPi / 180.0, 1.0e-5);
  EXPECT_GT(right.realized_angular_z_rad_s, 0.0);
}

TEST(CommandEncoder, ReportsSteeringAndDemandSaturationWithRealizedSiValues)
{
  const hw::CommandEncoder encoder(config());
  const auto turn = encoder.encode_base_motion({0.10, 10.0});
  ASSERT_EQ(turn.status, hw::CommandEncodingStatus::kEncoded);
  EXPECT_TRUE(turn.steering_saturated);
  EXPECT_NEAR(turn.encoded_steering_angle_rad, kPi / 4.0, 1.0e-5);

  const auto fast = encoder.encode_base_motion({0.30, 0.0});
  ASSERT_EQ(fast.status, hw::CommandEncodingStatus::kEncoded);
  EXPECT_TRUE(fast.traction_saturated);
  EXPECT_EQ(fast.traction_demand, 2000U);
  EXPECT_NEAR(fast.realized_linear_x_mps, 2000.0 * kSpeedPerDemand, 1.0e-12);
  EXPECT_LT(fast.realized_linear_x_mps, 0.30);
}

TEST(CommandEncoder, RejectsUnsupportedOrUnachievableMotionWithoutAFrame)
{
  const hw::CommandEncoder encoder(config());
  const auto park = encoder.encode_base_motion({0.0, 0.0});
  EXPECT_EQ(park.status, hw::CommandEncodingStatus::kParkRequested);
  EXPECT_FALSE(park.steering_target_raw.has_value());

  const auto spin = encoder.encode_base_motion({0.0, 0.1});
  EXPECT_EQ(spin.status, hw::CommandEncodingStatus::kRejectedInPlaceTurn);
  EXPECT_FALSE(spin.steering_target_raw.has_value());

  const auto too_slow = encoder.encode_base_motion({100.0 * kSpeedPerDemand, 0.0});
  EXPECT_EQ(too_slow.status, hw::CommandEncodingStatus::kRejectedBelowMinimumDemand);
  EXPECT_FALSE(too_slow.steering_target_raw.has_value());

  const auto invalid = encoder.encode_base_motion(
    {std::numeric_limits<double>::quiet_NaN(), 0.0});
  EXPECT_EQ(invalid.status, hw::CommandEncodingStatus::kRejectedNonFinite);
}

TEST(CommandEncoder, SteeringPreparationAllowsOnlyExplicitDockingEnvelope)
{
  const hw::CommandEncoder encoder(config());
  const auto left = encoder.encode_steering_preparation({kPi / 2.0});
  ASSERT_EQ(left.status, hw::CommandEncodingStatus::kEncoded);
  ASSERT_TRUE(left.steering_target_raw.has_value());
  EXPECT_EQ(*left.steering_target_raw, 3786462);

  const auto right = encoder.encode_steering_preparation({-kPi / 2.0});
  ASSERT_EQ(right.status, hw::CommandEncodingStatus::kEncoded);
  ASSERT_TRUE(right.steering_target_raw.has_value());
  EXPECT_EQ(*right.steering_target_raw, -3675578);

  const auto beyond = encoder.encode_steering_preparation({kPi});
  EXPECT_EQ(beyond.status, hw::CommandEncodingStatus::kRejectedOutOfRange);
  EXPECT_FALSE(beyond.steering_target_raw.has_value());
}

TEST(CommandEncoder, DockingPivotBindsNinetyDegreeSteeringAndYawRate)
{
  const hw::CommandEncoder encoder(config());
  const double requested_yaw_rate = 0.04 / config().effective_wheelbase_m;

  const auto left = encoder.encode_docking_pivot({kPi / 2.0, requested_yaw_rate});
  ASSERT_EQ(left.status, hw::CommandEncodingStatus::kEncoded);
  ASSERT_TRUE(left.steering_target_raw.has_value());
  EXPECT_EQ(*left.steering_target_raw, 3786462);
  EXPECT_EQ(left.drive_action, hw::DriveLiftAction::kForward);
  EXPECT_GT(left.traction_demand, 0U);
  EXPECT_NEAR(left.realized_angular_z_rad_s, requested_yaw_rate, 1.0e-4);

  const auto right = encoder.encode_docking_pivot({-kPi / 2.0, requested_yaw_rate});
  ASSERT_EQ(right.status, hw::CommandEncodingStatus::kEncoded);
  EXPECT_EQ(right.drive_action, hw::DriveLiftAction::kReverse);
  EXPECT_GT(right.realized_angular_z_rad_s, 0.0);

  const auto ordinary_turn = encoder.encode_docking_pivot({kPi / 4.0, requested_yaw_rate});
  EXPECT_EQ(ordinary_turn.status, hw::CommandEncodingStatus::kRejectedOutOfRange);
  const auto stopped = encoder.encode_docking_pivot({kPi / 2.0, 0.0});
  EXPECT_EQ(stopped.status, hw::CommandEncodingStatus::kRejectedOutOfRange);
}

TEST(CommandEncoder, RejectsContradictoryConfiguration)
{
  auto invalid = config();
  invalid.maximum_traction_demand = 199;
  EXPECT_THROW(static_cast<void>(hw::CommandEncoder{invalid}), std::invalid_argument);

  invalid = config();
  invalid.docking_pivot_limit_rad = 0.5;
  EXPECT_THROW(static_cast<void>(hw::CommandEncoder{invalid}), std::invalid_argument);
}

TEST(CommandEncoder, ConfiguredFastSpeedsReachWireDemandWithoutHiddenLowSpeedCap)
{
  auto fast = config();
  fast.wheel_speed_limit_mps = 1.0;
  fast.maximum_traction_demand = static_cast<std::uint16_t>(std::ceil(1.0 / kSpeedPerDemand));
  const hw::CommandEncoder encoder(fast);
  for (const double speed : {1.0, -1.0, 0.3, -0.3}) {
    const auto command = encoder.encode_base_motion({speed, 0.0});
    ASSERT_EQ(command.status, hw::CommandEncodingStatus::kEncoded);
    EXPECT_FALSE(command.traction_saturated);
    EXPECT_NEAR(command.realized_linear_x_mps, speed, kSpeedPerDemand / 2.0);
    EXPECT_EQ(command.traction_demand,
      static_cast<std::uint16_t>(std::llround(std::abs(speed) / kSpeedPerDemand)));
  }
  // At maximum steering a 1 m/s wheel cannot produce 1 m/s at the fixed axle.
  const auto turning = encoder.encode_base_motion({1.0, 1.0 / fast.effective_wheelbase_m});
  EXPECT_TRUE(turning.traction_saturated);
  EXPECT_NEAR(turning.realized_linear_x_mps, std::cos(kPi / 4.0), kSpeedPerDemand);
}
