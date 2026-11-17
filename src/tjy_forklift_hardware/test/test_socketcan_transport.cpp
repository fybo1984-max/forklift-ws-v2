#include <gtest/gtest.h>

#include <linux/can.h>
#include <linux/can/error.h>

#include <cstdint>
#include <string>

#include "tjy_forklift_hardware/socketcan_transport.hpp"

namespace hw = tjy_forklift_hardware;

namespace
{

hw::DualCanTransportConfig config()
{
  return {
    "socketcan_netdev", "/run/lock", "can_drive_lift", 125000U,
    "can_steering", 1000000U};
}

}  // namespace

TEST(SocketCanTransport, RequiresTheAdmittedDualInterfaceContract)
{
  auto candidate = config();
  std::string error;
  EXPECT_TRUE(hw::valid_socketcan_transport_config(candidate, &error));
  EXPECT_TRUE(error.empty());

  candidate.driver_api = "pcan_basic";
  EXPECT_FALSE(hw::valid_socketcan_transport_config(candidate, &error));
  EXPECT_FALSE(error.empty());
  candidate = config();
  candidate.drive_lift_interface = candidate.steering_interface;
  EXPECT_FALSE(hw::valid_socketcan_transport_config(candidate, &error));
  candidate = config();
  candidate.drive_lift_bitrate = 0U;
  EXPECT_FALSE(hw::valid_socketcan_transport_config(candidate, &error));
  candidate = config();
  candidate.owner_lock_directory = "/tmp/split-owner-domain";
  EXPECT_FALSE(hw::valid_socketcan_transport_config(candidate, &error));
}

TEST(SocketCanTransport, ClassicStandardFrameImageRoundTripsExactly)
{
  const auto source = hw::make_frame(0x308U, {0x01, 0x02, 0x03, 0x04});
  const auto image = hw::encode_socketcan_frame(source);
  EXPECT_EQ(image.can_id, 0x308U);
  EXPECT_EQ(image.can_dlc, 4U);
  EXPECT_EQ(image.data[3], 0x04U);
  ASSERT_TRUE(hw::decode_socketcan_frame_image(image).has_value());
  EXPECT_EQ(*hw::decode_socketcan_frame_image(image), source);
}

TEST(SocketCanTransport, ReceiveFiltersMatchVerifiedPhysicalRoles)
{
  const auto steering = hw::receive_filter_contract(hw::CanBusRole::kSteering);
  ASSERT_TRUE(steering.has_value());
  EXPECT_EQ(steering->count, 4U);
  EXPECT_EQ(steering->identifiers[0], hw::kSteeringFeedbackId);
  EXPECT_EQ(steering->identifiers[1], hw::kForkHeightPdoId);
  EXPECT_EQ(steering->identifiers[2], hw::kHeightResponseId);

  const auto drive = hw::receive_filter_contract(hw::CanBusRole::kDriveLift);
  ASSERT_TRUE(drive.has_value());
  EXPECT_EQ(drive->count, 3U);
  EXPECT_EQ(drive->identifiers[0], hw::kTractionFeedbackId);
  EXPECT_EQ(drive->identifiers[1], hw::kFaultFeedbackId);
  EXPECT_EQ(drive->identifiers[2], hw::kBatteryFeedbackId);

  EXPECT_FALSE(hw::receive_filter_contract(
      static_cast<hw::CanBusRole>(99)).has_value());
}

TEST(SocketCanTransport, NeverDecodesErrorExtendedRemoteOrOversizeFramesAsFeedback)
{
  hw::SocketCanFrameImage image;
  image.can_id = CAN_ERR_FLAG | CAN_ERR_BUSOFF;
  image.can_dlc = 8U;
  EXPECT_FALSE(hw::decode_socketcan_frame_image(image).has_value());

  image.can_id = CAN_EFF_FLAG | 0x308U;
  EXPECT_FALSE(hw::decode_socketcan_frame_image(image).has_value());
  image.can_id = CAN_RTR_FLAG | 0x308U;
  EXPECT_FALSE(hw::decode_socketcan_frame_image(image).has_value());
  image.can_id = 0x308U;
  image.can_dlc = 9U;
  EXPECT_FALSE(hw::decode_socketcan_frame_image(image).has_value());
}
