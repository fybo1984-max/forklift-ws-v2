#include <chrono>
#include <cmath>

#include <gtest/gtest.h>

#include "tjy_forklift_bringup/keyboard_teleop_core.hpp"

namespace bringup = tjy_forklift_bringup;
using Clock = std::chrono::steady_clock;

TEST(KeyboardTeleopCore, ForwardSteeringReverseAndPark)
{
  const auto start = Clock::time_point{};
  bringup::KeyboardTeleopCore core({0.08, 0.875911, M_PI / 4.0, std::chrono::seconds(1)});

  EXPECT_TRUE(core.handle_key('w', start));
  auto command = core.command(start);
  EXPECT_EQ(command.kind, bringup::KeyboardCommandKind::kBaseMotion);
  EXPECT_DOUBLE_EQ(command.linear_x_mps, 0.08);

  EXPECT_TRUE(core.handle_key('a', start));
  command = core.command(start);
  EXPECT_GT(command.angular_z_rad_s, 0.0);

  EXPECT_TRUE(core.handle_key('s', start));
  command = core.command(start);
  EXPECT_DOUBLE_EQ(command.linear_x_mps, -0.08);
  EXPECT_LT(command.angular_z_rad_s, 0.0);

  EXPECT_TRUE(core.handle_key(' ', start));
  EXPECT_EQ(core.command(start).kind, bringup::KeyboardCommandKind::kPark);
}

TEST(KeyboardTeleopCore, ParksAfterKeyboardDeadmanExpires)
{
  const auto start = Clock::time_point{};
  bringup::KeyboardTeleopCore core({0.08, 0.875911, M_PI / 4.0, std::chrono::seconds(1)});
  ASSERT_TRUE(core.handle_key('w', start));
  EXPECT_EQ(
    core.command(start + std::chrono::milliseconds(999)).kind,
    bringup::KeyboardCommandKind::kBaseMotion);
  EXPECT_EQ(
    core.command(start + std::chrono::milliseconds(1001)).kind,
    bringup::KeyboardCommandKind::kPark);
}

TEST(KeyboardTeleopCore, CanPrepareAndCenterSteeringWhileParked)
{
  const auto start = Clock::time_point{};
  bringup::KeyboardTeleopCore core({0.08, 0.875911, M_PI / 4.0, std::chrono::seconds(1)});
  ASSERT_TRUE(core.handle_key('a', start));
  auto command = core.command(start);
  EXPECT_EQ(command.kind, bringup::KeyboardCommandKind::kSteeringPreparation);
  EXPECT_NEAR(command.steering_target_rad, M_PI / 36.0, 1.0e-12);

  ASSERT_TRUE(core.handle_key('c', start));
  command = core.command(start);
  EXPECT_EQ(command.kind, bringup::KeyboardCommandKind::kSteeringPreparation);
  EXPECT_DOUBLE_EQ(command.steering_target_rad, 0.0);

  ASSERT_TRUE(core.handle_key('q', start));
  EXPECT_TRUE(core.quit_requested());
  EXPECT_EQ(core.command(start).kind, bringup::KeyboardCommandKind::kPark);
}
