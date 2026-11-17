#include <gtest/gtest.h>

#include <chrono>
#include <limits>
#include <stdexcept>

#include "tjy_forklift_navigation/hold_aware_progress_checker.hpp"

namespace navigation = tjy_forklift_navigation;
namespace interfaces = tjy_forklift_interfaces::msg;
using namespace std::chrono_literals;

namespace
{

navigation::HoldAwareProgressConfig config()
{
  return {"odom", "base_footprint", 0.10, 20s, 250ms};
}

geometry_msgs::msg::PoseStamped pose(double x, double y = 0.0)
{
  geometry_msgs::msg::PoseStamped output;
  output.header.frame_id = "odom";
  output.pose.position.x = x;
  output.pose.position.y = y;
  output.pose.orientation.w = 1.0;
  return output;
}

interfaces::SafetyGate gate(std::uint64_t revision, bool permit, std::uint32_t mask = 0U)
{
  interfaces::SafetyGate output;
  output.header.frame_id = "base_footprint";
  output.motion_permitted = permit;
  output.hard_hold_mask = mask;
  output.gate_revision = revision;
  return output;
}

}  // namespace

TEST(HoldAwareProgressChecker, CountsOnlyMotionPermittedTime)
{
  navigation::HoldAwareProgressCore checker(config());
  const auto start = navigation::HoldAwareProgressCore::TimePoint{} + 1s;
  ASSERT_TRUE(checker.observe_gate(gate(1U, true), start));
  EXPECT_TRUE(checker.check(pose(0.0), start).progress_ok);
  for (int step = 1; step <= 100; ++step) {
    const auto now = start + step * 100ms;
    ASSERT_TRUE(checker.observe_gate(gate(1U, true), now));
    EXPECT_TRUE(checker.check(pose(0.0), now).progress_ok);
  }

  ASSERT_TRUE(checker.observe_gate(gate(2U, false, 1U << 3U), start + 10s));
  ASSERT_TRUE(checker.observe_gate(gate(2U, false, 1U << 3U), start + 110s));
  const auto held = checker.check(pose(0.0), start + 110s);
  EXPECT_TRUE(held.progress_ok);
  EXPECT_TRUE(held.timer_paused);
  EXPECT_EQ(held.active_elapsed, 10s);

  ASSERT_TRUE(checker.observe_gate(gate(3U, true), start + 110s));
  EXPECT_TRUE(checker.check(pose(0.0), start + 110s).progress_ok);
  navigation::ProgressDecision expired;
  for (int step = 1; step <= 101; ++step) {
    const auto now = start + 110s + step * 100ms;
    ASSERT_TRUE(checker.observe_gate(gate(3U, true), now));
    expired = checker.check(pose(0.0), now);
  }
  EXPECT_FALSE(expired.progress_ok);
  EXPECT_EQ(expired.active_elapsed, 20100ms);
}

TEST(HoldAwareProgressChecker, MovementResetsActiveAllowance)
{
  navigation::HoldAwareProgressCore checker(config());
  const auto start = navigation::HoldAwareProgressCore::TimePoint{} + 1s;
  ASSERT_TRUE(checker.observe_gate(gate(1U, true), start));
  EXPECT_TRUE(checker.check(pose(0.0), start).progress_ok);
  for (int step = 1; step < 190; ++step) {
    const auto now = start + step * 100ms;
    ASSERT_TRUE(checker.observe_gate(gate(1U, true), now));
    EXPECT_TRUE(checker.check(pose(0.0), now).progress_ok);
  }
  ASSERT_TRUE(checker.observe_gate(gate(1U, true), start + 19s));
  EXPECT_TRUE(checker.check(pose(0.11), start + 19s).progress_ok);
  for (int step = 191; step <= 380; ++step) {
    const auto now = start + step * 100ms;
    ASSERT_TRUE(checker.observe_gate(gate(1U, true), now));
    EXPECT_TRUE(checker.check(pose(0.11), now).progress_ok);
  }
  const auto after_reset = checker.check(pose(0.11), start + 38s);
  EXPECT_TRUE(after_reset.progress_ok);
  EXPECT_EQ(after_reset.active_elapsed, 19s);
}

TEST(HoldAwareProgressChecker, MissingOrStaleGatePausesWithoutConsumingAllowance)
{
  navigation::HoldAwareProgressCore checker(config());
  const auto start = navigation::HoldAwareProgressCore::TimePoint{} + 1s;
  const auto missing = checker.check(pose(0.0), start);
  EXPECT_TRUE(missing.progress_ok);
  EXPECT_TRUE(missing.timer_paused);
  EXPECT_FALSE(missing.gate_fresh);

  ASSERT_TRUE(checker.observe_gate(gate(1U, true), start + 1ms));
  const auto stale = checker.check(pose(0.0), start + 251ms);
  EXPECT_TRUE(stale.progress_ok);
  EXPECT_TRUE(stale.timer_paused);
  EXPECT_FALSE(stale.gate_fresh);
  EXPECT_EQ(stale.active_elapsed, 0ns);
}

TEST(HoldAwareProgressChecker, HoldResumePreservesBaselineAndExcludesHeldTime)
{
  navigation::HoldAwareProgressCore checker(config());
  const auto start = navigation::HoldAwareProgressCore::TimePoint{} + 1s;
  ASSERT_TRUE(checker.observe_gate(gate(1U, true), start));
  EXPECT_TRUE(checker.check(pose(0.0), start).progress_ok);
  for (int step = 1; step <= 50; ++step) {
    const auto now = start + step * 100ms;
    ASSERT_TRUE(checker.observe_gate(gate(1U, true), now));
    EXPECT_TRUE(checker.check(pose(0.0), now).progress_ok);
  }

  ASSERT_TRUE(checker.observe_gate(gate(2U, false, 1U), start + 5s));
  EXPECT_TRUE(checker.check(pose(0.09), start + 105s).progress_ok);
  ASSERT_TRUE(checker.observe_gate(gate(3U, true), start + 105s));
  EXPECT_EQ(checker.check(pose(0.09), start + 105s).active_elapsed, 5s);

  ASSERT_TRUE(checker.observe_gate(gate(3U, true), start + 5100ms + 100s));
  const auto reset_by_total_displacement = checker.check(
    pose(0.11), start + 5100ms + 100s);
  EXPECT_TRUE(reset_by_total_displacement.progress_ok);
  EXPECT_EQ(reset_by_total_displacement.active_elapsed, 0ns);
}

TEST(HoldAwareProgressChecker, ContradictoryOrRegressedGateFailsAction)
{
  navigation::HoldAwareProgressCore checker(config());
  const auto start = navigation::HoldAwareProgressCore::TimePoint{} + 1s;
  ASSERT_TRUE(checker.observe_gate(gate(2U, true), start));
  EXPECT_FALSE(checker.observe_gate(gate(2U, false, 8U), start + 1ms));
  const auto fault = checker.check(pose(0.0), start + 2ms);
  EXPECT_FALSE(fault.progress_ok);
  EXPECT_TRUE(fault.timer_paused);
  EXPECT_TRUE(fault.fault_latched);
}

TEST(HoldAwareProgressChecker, StationaryTelemetryMayChangeWithinGateRevision)
{
  navigation::HoldAwareProgressCore checker(config());
  const auto start = navigation::HoldAwareProgressCore::TimePoint{} + 1s;
  auto stopped = gate(2U, true);
  stopped.stationary_feedback_fresh = true;
  stopped.stationary = true;
  ASSERT_TRUE(checker.observe_gate(stopped, start));
  EXPECT_TRUE(checker.check(pose(0.0), start).progress_ok);

  auto moving = stopped;
  moving.stationary = false;
  ASSERT_TRUE(checker.observe_gate(moving, start + 100ms));
  const auto decision = checker.check(pose(0.01), start + 100ms);
  EXPECT_TRUE(decision.progress_ok);
  EXPECT_FALSE(decision.fault_latched);
}

TEST(HoldAwareProgressChecker, UnexplainedHoldAndClockRegressionSurviveReset)
{
  const auto start = navigation::HoldAwareProgressCore::TimePoint{} + 1s;
  navigation::HoldAwareProgressCore unexplained_hold(config());
  ASSERT_TRUE(unexplained_hold.observe_gate(gate(1U, true), start));
  EXPECT_FALSE(unexplained_hold.observe_gate(gate(2U, false), start + 1ms));
  unexplained_hold.reset_progress();
  const auto held_fault = unexplained_hold.check(pose(0.0), start + 2ms);
  EXPECT_FALSE(held_fault.progress_ok);
  EXPECT_TRUE(held_fault.fault_latched);

  navigation::HoldAwareProgressCore regressed_clock(config());
  ASSERT_TRUE(regressed_clock.observe_gate(gate(1U, true), start + 2ms));
  EXPECT_FALSE(regressed_clock.observe_gate(gate(1U, true), start + 1ms));
  regressed_clock.reset_progress();
  const auto clock_fault = regressed_clock.check(pose(0.0), start + 3ms);
  EXPECT_FALSE(clock_fault.progress_ok);
  EXPECT_TRUE(clock_fault.fault_latched);
}

TEST(HoldAwareProgressChecker, RejectsMalformedPoseAndConfiguration)
{
  navigation::HoldAwareProgressCore checker(config());
  const auto start = navigation::HoldAwareProgressCore::TimePoint{} + 1s;
  ASSERT_TRUE(checker.observe_gate(gate(1U, true), start));
  auto malformed = pose(0.0);
  malformed.pose.position.x = std::numeric_limits<double>::infinity();
  const auto rejected = checker.check(malformed, start + 1ms);
  EXPECT_FALSE(rejected.progress_ok);
  EXPECT_TRUE(rejected.fault_latched);

  auto invalid = config();
  invalid.required_movement_radius_m = 0.0;
  EXPECT_THROW(navigation::HoldAwareProgressCore bad(invalid), std::invalid_argument);
}
