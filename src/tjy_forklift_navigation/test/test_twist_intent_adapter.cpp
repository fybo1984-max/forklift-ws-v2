#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "geometry_msgs/msg/twist.hpp"
#include "tjy_forklift_navigation/twist_intent_adapter.hpp"

namespace navigation = tjy_forklift_navigation;
using namespace std::chrono_literals;

namespace
{

navigation::TwistIntentPolicy policy()
{
  return {0.30, 0.875911, std::acos(-1.0) / 4.0, 0.025, 0.30, 250ms};
}

geometry_msgs::msg::Twist twist(double linear_x, double angular_z = 0.0)
{
  geometry_msgs::msg::Twist output;
  output.linear.x = linear_x;
  output.angular.z = angular_z;
  return output;
}

bool has_issue(const navigation::NavigationIntent & intent, navigation::TwistIntentIssue issue)
{
  return (intent.issue_mask & navigation::twist_intent_issue_bit(issue)) != 0U;
}

}  // namespace

TEST(TwistIntentAdapter, RequiresCurrentNavigationAuthority)
{
  navigation::TwistIntentAdapter adapter(policy());
  const auto now = navigation::TwistIntentAdapter::TimePoint{} + 1s;
  const auto ignored = adapter.observe_twist(twist(0.1), now, true);
  EXPECT_FALSE(ignored.publish);
  EXPECT_TRUE(has_issue(ignored, navigation::TwistIntentIssue::kNoNavigationAuthority));

  EXPECT_TRUE(adapter.observe_authority_ack(
    navigation::IntentAuthority::kNavigation, 7U, now));
  const auto first_park = adapter.observe_twist(twist(0.1), now + 1ms, true);
  ASSERT_TRUE(first_park.publish);
  EXPECT_TRUE(first_park.park);
  EXPECT_EQ(first_park.sequence, 1U);
  const auto accepted = adapter.observe_twist(twist(0.1), now + 2ms, true);
  ASSERT_TRUE(accepted.publish);
  EXPECT_FALSE(accepted.park);
  EXPECT_EQ(accepted.authority_epoch, 7U);
  EXPECT_EQ(accepted.sequence, 2U);
  EXPECT_DOUBLE_EQ(accepted.linear_x_mps, 0.1);
}

TEST(TwistIntentAdapter, ReversePassesThroughAndInPlaceRotationIsRejected)
{
  navigation::TwistIntentAdapter adapter(policy());
  const auto now = navigation::TwistIntentAdapter::TimePoint{} + 1s;
  ASSERT_TRUE(adapter.observe_authority_ack(
    navigation::IntentAuthority::kNavigation, 1U, now));
  ASSERT_TRUE(adapter.heartbeat(now + 1ms, true).park);
  const auto reverse = adapter.observe_twist(twist(-0.2, 0.1), now + 2ms, true);
  EXPECT_TRUE(reverse.publish);
  EXPECT_FALSE(reverse.park);
  EXPECT_DOUBLE_EQ(reverse.linear_x_mps, -0.2);
  EXPECT_DOUBLE_EQ(reverse.angular_z_rad_s, 0.1);
  EXPECT_EQ(reverse.issue_mask, 0U);
  EXPECT_FALSE(adapter.fault_latched());

  const auto forward = adapter.observe_twist(twist(0.1), now + 3ms, true);
  EXPECT_FALSE(forward.park);
  EXPECT_FALSE(adapter.fault_latched());

  const auto rejected = adapter.observe_twist(twist(0.0, 0.1), now + 4ms, true);
  EXPECT_TRUE(rejected.publish);
  EXPECT_TRUE(rejected.park);
  EXPECT_TRUE(has_issue(rejected, navigation::TwistIntentIssue::kUnsupportedInPlaceRotation));
  EXPECT_TRUE(adapter.fault_latched());
}

TEST(TwistIntentAdapter, MalformedOrUnrealizableTwistLatchesParkForEpoch)
{
  navigation::TwistIntentAdapter adapter(policy());
  const auto now = navigation::TwistIntentAdapter::TimePoint{} + 1s;
  ASSERT_TRUE(adapter.observe_authority_ack(
    navigation::IntentAuthority::kNavigation, 3U, now));
  ASSERT_TRUE(adapter.heartbeat(now + 1ms, true).park);

  auto lateral = twist(0.1);
  lateral.linear.y = 0.01;
  const auto rejected = adapter.observe_twist(lateral, now + 2ms, true);
  EXPECT_TRUE(rejected.park);
  EXPECT_TRUE(has_issue(rejected, navigation::TwistIntentIssue::kInvalidTwist));

  const auto later_valid = adapter.observe_twist(twist(0.1), now + 3ms, true);
  EXPECT_TRUE(later_valid.park);
  EXPECT_TRUE(has_issue(later_valid, navigation::TwistIntentIssue::kInvalidTwist));

  ASSERT_TRUE(adapter.observe_authority_ack(
    navigation::IntentAuthority::kNavigation, 4U, now + 4ms));
  ASSERT_TRUE(adapter.heartbeat(now + 5ms, true).park);
  const auto recovered = adapter.observe_twist(twist(0.1), now + 6ms, true);
  EXPECT_FALSE(recovered.park);
  EXPECT_EQ(recovered.sequence, 2U);
}

TEST(TwistIntentAdapter, RejectsBodyOverspeedAndClampsSteeringEnvelope)
{
  navigation::TwistIntentAdapter speed_adapter(policy());
  const auto now = navigation::TwistIntentAdapter::TimePoint{} + 1s;
  ASSERT_TRUE(speed_adapter.observe_authority_ack(
    navigation::IntentAuthority::kNavigation, 1U, now));
  ASSERT_TRUE(speed_adapter.heartbeat(now + 1ms, true).park);
  const auto speed = speed_adapter.observe_twist(twist(0.31), now + 2ms, true);
  EXPECT_TRUE(speed.park);
  EXPECT_TRUE(has_issue(speed, navigation::TwistIntentIssue::kSpeedLimitExceeded));

  navigation::TwistIntentAdapter steering_adapter(policy());
  ASSERT_TRUE(steering_adapter.observe_authority_ack(
    navigation::IntentAuthority::kNavigation, 1U, now));
  ASSERT_TRUE(steering_adapter.heartbeat(now + 1ms, true).park);
  const double over_limit_yaw_rate = 0.2 / 0.875911 * 1.01;
  const auto steering = steering_adapter.observe_twist(
    twist(0.2, over_limit_yaw_rate), now + 2ms, true);
  EXPECT_FALSE(steering.park);
  EXPECT_FALSE(steering_adapter.fault_latched());
  EXPECT_TRUE(has_issue(steering, navigation::TwistIntentIssue::kSteeringLimitExceeded));
  const double limited_angle = std::atan(
    policy().effective_wheelbase_m * steering.angular_z_rad_s /
    steering.linear_x_mps);
  EXPECT_NEAR(limited_angle, policy().maximum_steering_angle_rad, 1.0e-12);

  const auto recovered = steering_adapter.observe_twist(
    twist(0.1, 0.01), now + 3ms, true);
  EXPECT_FALSE(recovered.park);
  EXPECT_FALSE(steering_adapter.fault_latched());
}

TEST(TwistIntentAdapter, SteeringClampAlsoHonorsDrivenWheelSpeed)
{
  navigation::TwistIntentAdapter adapter(policy());
  const auto now = navigation::TwistIntentAdapter::TimePoint{} + 1s;
  ASSERT_TRUE(adapter.observe_authority_ack(
    navigation::IntentAuthority::kNavigation, 1U, now));
  ASSERT_TRUE(adapter.heartbeat(now + 1ms, true).park);

  const auto limited = adapter.observe_twist(twist(0.30, 1.0), now + 2ms, true);
  ASSERT_TRUE(limited.publish);
  EXPECT_FALSE(limited.park);
  EXPECT_TRUE(has_issue(
    limited, navigation::TwistIntentIssue::kSteeringLimitExceeded));
  EXPECT_TRUE(has_issue(
    limited, navigation::TwistIntentIssue::kWheelSpeedLimitExceeded));
  const double steering_angle = std::atan(
    policy().effective_wheelbase_m * limited.angular_z_rad_s /
    limited.linear_x_mps);
  EXPECT_NEAR(steering_angle, policy().maximum_steering_angle_rad, 1.0e-12);
  const double wheel_speed =
    limited.linear_x_mps / std::cos(steering_angle);
  EXPECT_NEAR(wheel_speed, policy().maximum_wheel_speed_mps, 1.0e-12);
}

TEST(TwistIntentAdapter, RaisesStartupRampToMinimumExecutableWheelSpeed)
{
  navigation::TwistIntentAdapter adapter(policy());
  const auto now = navigation::TwistIntentAdapter::TimePoint{} + 1s;
  ASSERT_TRUE(adapter.observe_authority_ack(
    navigation::IntentAuthority::kNavigation, 1U, now));
  ASSERT_TRUE(adapter.heartbeat(now + 1ms, true).park);

  const auto straight = adapter.observe_twist(twist(0.01), now + 2ms, true);
  ASSERT_TRUE(straight.publish);
  EXPECT_FALSE(straight.park);
  EXPECT_FALSE(adapter.fault_latched());
  EXPECT_TRUE(has_issue(
    straight, navigation::TwistIntentIssue::kBelowMinimumWheelSpeed));
  EXPECT_NEAR(straight.linear_x_mps, 0.025, 1.0e-12);
  EXPECT_DOUBLE_EQ(straight.angular_z_rad_s, 0.0);

  const auto curved = adapter.observe_twist(twist(0.01, 0.005), now + 3ms, true);
  ASSERT_FALSE(curved.park);
  EXPECT_FALSE(adapter.fault_latched());
  EXPECT_NEAR(
    curved.angular_z_rad_s / curved.linear_x_mps,
    0.005 / 0.01, 1.0e-12);

  const auto normal = adapter.observe_twist(twist(0.10), now + 4ms, true);
  EXPECT_FALSE(normal.park);
  EXPECT_DOUBLE_EQ(normal.linear_x_mps, 0.10);
}

TEST(TwistIntentAdapter, LimitsCurvedWheelSpeedWithoutLatchingPark)
{
  navigation::TwistIntentAdapter adapter(policy());
  const auto now = navigation::TwistIntentAdapter::TimePoint{} + 1s;
  ASSERT_TRUE(adapter.observe_authority_ack(
    navigation::IntentAuthority::kNavigation, 1U, now));
  ASSERT_TRUE(adapter.heartbeat(now + 1ms, true).park);

  constexpr double input_linear = 0.29;
  const double steering_angle = std::acos(-1.0) / 6.0;
  const double input_yaw =
    input_linear * std::tan(steering_angle) / policy().effective_wheelbase_m;
  const auto limited = adapter.observe_twist(
    twist(input_linear, input_yaw), now + 2ms, true);

  ASSERT_TRUE(limited.publish);
  EXPECT_FALSE(limited.park);
  EXPECT_FALSE(adapter.fault_latched());
  EXPECT_TRUE(has_issue(
    limited, navigation::TwistIntentIssue::kWheelSpeedLimitExceeded));
  EXPECT_NEAR(
    limited.angular_z_rad_s / limited.linear_x_mps,
    input_yaw / input_linear, 1.0e-12);
  const double limited_steering = std::atan(
    policy().effective_wheelbase_m * limited.angular_z_rad_s /
    limited.linear_x_mps);
  const double limited_wheel_speed =
    limited.linear_x_mps / std::cos(limited_steering);
  EXPECT_NEAR(limited_wheel_speed, policy().maximum_wheel_speed_mps, 1.0e-12);

  const auto next_normal = adapter.observe_twist(twist(0.10), now + 3ms, true);
  EXPECT_FALSE(next_normal.park);
  EXPECT_FALSE(adapter.fault_latched());
  EXPECT_EQ(next_normal.authority_epoch, 1U);
  EXPECT_DOUBLE_EQ(next_normal.linear_x_mps, 0.10);
}

TEST(TwistIntentAdapter, StaleMotionBecomesParkAndIsNeverHeartbeatReplayed)
{
  navigation::TwistIntentAdapter adapter(policy());
  const auto now = navigation::TwistIntentAdapter::TimePoint{} + 1s;
  ASSERT_TRUE(adapter.observe_authority_ack(
    navigation::IntentAuthority::kNavigation, 1U, now));
  ASSERT_TRUE(adapter.heartbeat(now + 1ms, true).park);
  const auto motion = adapter.observe_twist(twist(0.2), now + 2ms, true);
  ASSERT_FALSE(motion.park);
  EXPECT_FALSE(adapter.heartbeat(now + 200ms, true).publish);

  // Motion was received at now+2 ms; equality with the 250 ms lease expires.
  const auto stale = adapter.heartbeat(now + 252ms, true);
  EXPECT_TRUE(stale.publish);
  EXPECT_TRUE(stale.park);
  EXPECT_TRUE(has_issue(stale, navigation::TwistIntentIssue::kStaleCommand));
  const auto later = adapter.heartbeat(now + 300ms, true);
  EXPECT_TRUE(later.publish);
  EXPECT_TRUE(later.park);
  EXPECT_TRUE(has_issue(later, navigation::TwistIntentIssue::kMissingCommand));
}

TEST(TwistIntentAdapter, ExplicitZeroAndInactiveLifecycleKeepParkHeartbeat)
{
  navigation::TwistIntentAdapter adapter(policy());
  const auto now = navigation::TwistIntentAdapter::TimePoint{} + 1s;
  ASSERT_TRUE(adapter.observe_authority_ack(
    navigation::IntentAuthority::kNavigation, 2U, now));
  ASSERT_TRUE(adapter.heartbeat(now + 1ms, true).park);
  const auto zero = adapter.observe_twist(twist(0.0), now + 2ms, true);
  EXPECT_TRUE(zero.publish);
  EXPECT_TRUE(zero.park);
  const auto zero_heartbeat = adapter.heartbeat(now + 100ms, true);
  EXPECT_TRUE(zero_heartbeat.publish);
  EXPECT_TRUE(zero_heartbeat.park);

  const auto inactive = adapter.heartbeat(now + 200ms, false);
  EXPECT_TRUE(inactive.publish);
  EXPECT_TRUE(inactive.park);
  EXPECT_TRUE(has_issue(inactive, navigation::TwistIntentIssue::kLifecycleInactive));
}

TEST(TwistIntentAdapter, AuthorityConflictAndClockRegressionFailClosed)
{
  navigation::TwistIntentAdapter adapter(policy());
  const auto now = navigation::TwistIntentAdapter::TimePoint{} + 2s;
  ASSERT_TRUE(adapter.observe_authority_ack(
    navigation::IntentAuthority::kNavigation, 5U, now));
  EXPECT_FALSE(adapter.observe_authority_ack(
    navigation::IntentAuthority::kOther, 5U, now + 1ms));
  const auto conflict = adapter.heartbeat(now + 2ms, true);
  EXPECT_TRUE(conflict.park);
  EXPECT_TRUE(has_issue(conflict, navigation::TwistIntentIssue::kAuthorityConflict));

  const auto regression = adapter.observe_twist(twist(0.1), now, true);
  EXPECT_TRUE(regression.park);
  EXPECT_TRUE(has_issue(regression, navigation::TwistIntentIssue::kClockRegressed));
}

TEST(TwistIntentAdapter, InactiveTwistCanOnlyParkAndCannotReplayAfterReactivate)
{
  navigation::TwistIntentAdapter adapter(policy());
  const auto now = navigation::TwistIntentAdapter::TimePoint{} + 1s;
  ASSERT_TRUE(adapter.observe_authority_ack(
    navigation::IntentAuthority::kNavigation, 3U, now));
  ASSERT_TRUE(adapter.heartbeat(now + 1ms, true).park);

  const auto inactive = adapter.observe_twist(twist(0.2), now + 2ms, false);
  ASSERT_TRUE(inactive.publish);
  EXPECT_TRUE(inactive.park);
  EXPECT_TRUE(has_issue(inactive, navigation::TwistIntentIssue::kLifecycleInactive));

  const auto reactivated = adapter.heartbeat(now + 3ms, true);
  EXPECT_TRUE(reactivated.publish);
  EXPECT_TRUE(reactivated.park);
  EXPECT_TRUE(has_issue(reactivated, navigation::TwistIntentIssue::kMissingCommand));

  const auto fresh = adapter.observe_twist(twist(0.2), now + 4ms, true);
  EXPECT_TRUE(fresh.publish);
  EXPECT_FALSE(fresh.park);
}

TEST(TwistIntentAdapter, OdometryHoldClearsMotionAndRequiresNewTwistAfterRecovery)
{
  navigation::TwistIntentAdapter adapter(policy());
  const auto now = navigation::TwistIntentAdapter::TimePoint{} + 1s;
  ASSERT_TRUE(adapter.observe_authority_ack(
    navigation::IntentAuthority::kNavigation, 8U, now));
  ASSERT_TRUE(adapter.heartbeat(now + 1ms, true).park);
  ASSERT_FALSE(adapter.observe_twist(twist(0.2), now + 2ms, true).park);

  const auto held = adapter.force_park(
    now + 3ms, navigation::TwistIntentIssue::kOdometryUnavailable);
  ASSERT_TRUE(held.publish);
  EXPECT_TRUE(held.park);
  EXPECT_TRUE(has_issue(held, navigation::TwistIntentIssue::kOdometryUnavailable));

  const auto recovered_heartbeat = adapter.heartbeat(now + 4ms, true);
  EXPECT_TRUE(recovered_heartbeat.publish);
  EXPECT_TRUE(recovered_heartbeat.park);
  EXPECT_TRUE(has_issue(
    recovered_heartbeat, navigation::TwistIntentIssue::kMissingCommand));
  EXPECT_FALSE(adapter.observe_twist(twist(0.2), now + 5ms, true).park);
}

TEST(TwistIntentAdapter, RejectsInvalidPolicy)
{
  auto invalid = policy();
  invalid.command_timeout = 0ms;
  EXPECT_THROW(navigation::TwistIntentAdapter adapter(invalid), std::invalid_argument);
  invalid = policy();
  invalid.maximum_steering_angle_rad = std::acos(-1.0) / 2.0;
  EXPECT_THROW(navigation::TwistIntentAdapter adapter(invalid), std::invalid_argument);
}
