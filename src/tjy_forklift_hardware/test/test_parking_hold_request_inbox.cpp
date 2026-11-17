#include <gtest/gtest.h>

#include <string>

#include "tjy_forklift_hardware/parking_hold_request_inbox.hpp"

namespace hardware = tjy_forklift_hardware;
using Request = tjy_forklift_interfaces::msg::ParkingHoldRequest;

namespace
{

Request request(std::uint64_t revision, const std::string & reason)
{
  Request output;
  output.hold_requested = true;
  output.request_revision = revision;
  output.reason = reason;
  return output;
}

TEST(ParkingHoldRequestInbox, AcceptsNewAndIdenticalHeartbeat)
{
  hardware::ParkingHoldRequestInbox inbox;
  EXPECT_EQ(
    inbox.observe(request(7U, "bringup evidence expired")),
    hardware::ParkingHoldRequestResult::kAcceptedNew);
  EXPECT_EQ(
    inbox.observe(request(7U, "bringup evidence expired")),
    hardware::ParkingHoldRequestResult::kAcceptedIdempotent);
  ASSERT_TRUE(inbox.accepted_revision().has_value());
  EXPECT_EQ(*inbox.accepted_revision(), 7U);
}

TEST(ParkingHoldRequestInbox, AcceptsStrictlyNewerRevision)
{
  hardware::ParkingHoldRequestInbox inbox;
  ASSERT_EQ(
    inbox.observe(request(7U, "first hold")),
    hardware::ParkingHoldRequestResult::kAcceptedNew);
  EXPECT_EQ(
    inbox.observe(request(8U, "new hold evidence")),
    hardware::ParkingHoldRequestResult::kAcceptedNew);
}

TEST(ParkingHoldRequestInbox, RejectsReleaseMalformedAndUnboundedReason)
{
  hardware::ParkingHoldRequestInbox inbox;
  auto release = request(1U, "release");
  release.hold_requested = false;
  EXPECT_EQ(
    inbox.observe(release), hardware::ParkingHoldRequestResult::kRejectedMalformed);
  EXPECT_EQ(
    inbox.observe(request(0U, "zero revision")),
    hardware::ParkingHoldRequestResult::kRejectedMalformed);
  EXPECT_EQ(
    inbox.observe(request(1U, "")),
    hardware::ParkingHoldRequestResult::kRejectedMalformed);
  EXPECT_EQ(
    inbox.observe(request(
      1U, std::string(hardware::ParkingHoldRequestInbox::kMaximumReasonBytes + 1U, 'x'))),
    hardware::ParkingHoldRequestResult::kRejectedMalformed);
}

TEST(ParkingHoldRequestInbox, RejectsReplayAndSameRevisionContradiction)
{
  hardware::ParkingHoldRequestInbox inbox;
  ASSERT_EQ(
    inbox.observe(request(7U, "immutable reason")),
    hardware::ParkingHoldRequestResult::kAcceptedNew);
  EXPECT_EQ(
    inbox.observe(request(6U, "older")),
    hardware::ParkingHoldRequestResult::kRejectedReplayOrContradiction);
  EXPECT_EQ(
    inbox.observe(request(7U, "changed reason")),
    hardware::ParkingHoldRequestResult::kRejectedReplayOrContradiction);
}

}  // namespace
