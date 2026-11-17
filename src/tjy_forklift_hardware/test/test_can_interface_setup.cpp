#include <gtest/gtest.h>

#include <string>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_hardware/can_interface_setup.hpp"

namespace hw = tjy_forklift_hardware;

namespace
{

hw::DualCanInterfaceSetup load_setup()
{
  return hw::make_can_interface_setup(
    tjy_forklift_config::parse_vehicle_configuration_file(TJY_VEHICLE_CONFIG_PATH));
}

}  // namespace

TEST(CanInterfaceSetup, AcceptsOnlyReviewedPhysicalRoles)
{
  const auto setup = load_setup();
  const hw::ObservedCanInterface steering{
    "can_steering", "pcan", setup.usb_path, 0U};
  const hw::ObservedCanInterface drive_lift{
    "can_drive_lift", "pcan", setup.usb_path, 1U};
  std::string error;
  EXPECT_TRUE(hw::validate_can_interface_identity(
      setup, steering, drive_lift, &error)) << error;

  auto swapped = drive_lift;
  swapped.device_port = 0U;
  EXPECT_FALSE(hw::validate_can_interface_identity(
      setup, steering, swapped, &error));
  EXPECT_NE(error.find("can_drive_lift"), std::string::npos);
}

TEST(CanInterfaceSetup, BuildsPassiveCommandsWithoutShell)
{
  const auto commands = hw::make_can_interface_commands(
    load_setup(), hw::CanInterfaceMode::kPassiveListenOnly);
  ASSERT_EQ(commands.size(), 8U);
  EXPECT_EQ(commands[0], hw::ProcessArguments(
      {"/sbin/ip", "link", "set", "dev", "can_steering", "down"}));
  EXPECT_EQ(commands[1], hw::ProcessArguments(
      {"/sbin/ip", "link", "set", "dev", "can_drive_lift", "down"}));
  EXPECT_EQ(commands[2], hw::ProcessArguments({
      "/sbin/ip", "link", "set", "dev", "can_steering", "type", "can",
      "bitrate", "1000000", "sample-point", "0.750", "sjw", "1",
      "restart-ms", "100", "berr-reporting", "on", "listen-only", "on"}));
  EXPECT_EQ(commands[4], hw::ProcessArguments({
      "/sbin/ip", "link", "set", "dev", "can_drive_lift", "type", "can",
      "bitrate", "125000", "sample-point", "0.875", "sjw", "1",
      "restart-ms", "100", "berr-reporting", "on", "listen-only", "on"}));
}

TEST(CanInterfaceSetup, OwnerModeExplicitlyDisablesListenOnly)
{
  const auto commands = hw::make_can_interface_commands(
    load_setup(), hw::CanInterfaceMode::kOwnerWritable);
  ASSERT_GT(commands[2].size(), 1U);
  EXPECT_EQ(commands[2].back(), "off");
  EXPECT_EQ(commands[4].back(), "off");
}
