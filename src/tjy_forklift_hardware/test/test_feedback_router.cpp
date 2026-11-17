#include <gtest/gtest.h>

#include <chrono>

#include "tjy_forklift_hardware/feedback_router.hpp"

namespace hw = tjy_forklift_hardware;
using namespace std::chrono_literals;

namespace
{

hw::ProtocolCalibration calibration()
{
  return {0.0001297674209770115, 55442, 41455.77777, 19982, 0.096,
    0.00005578647998249836};
}

hw::CanOwnerCoreConfig owner_config()
{
  hw::CanOwnerCoreConfig config;
  config.arbiter.intent_timeout = 250ms;
  config.health.required_feedback_mask = 0x0FU;
  config.health.feedback_timeouts = {500ms, 750ms, 250ms, 500ms};
  config.parking.frame_gap = 3ms;
  config.parking.steering_period = 100ms;
  config.parking.drive_lift_period = 60ms;
  config.steering_hold_min_raw = -3675578;
  config.steering_hold_max_raw = 3786462;
  return config;
}

}  // namespace

TEST(FeedbackRouter, RoutesVerifiedFeedbackToIndependentFreshnessChannels)
{
  hw::CanOwnerCore owner(owner_config());
  hw::FeedbackRouter router(calibration());
  const auto now = hw::MonotonicTime{1s};

  EXPECT_EQ(router.observe(
      hw::CanBusRole::kDriveLift,
      hw::make_frame(hw::kTractionFeedbackId, {1, 0, 0, 0, 0, 0, 0, 0}),
      now, owner), hw::FeedbackRouteStatus::kAccepted);
  EXPECT_EQ(router.observe(
      hw::CanBusRole::kSteering,
      hw::make_frame(hw::kSteeringFeedbackId, {0, 0, 0x92, 0xD8, 0, 0, 0}),
      now, owner), hw::FeedbackRouteStatus::kAccepted);
  EXPECT_TRUE(router.snapshot().traction.has_value());
  EXPECT_TRUE(router.snapshot().steering.has_value());
  EXPECT_TRUE(owner.parking_armed());

  EXPECT_EQ(router.observe(
      hw::CanBusRole::kSteering,
      hw::make_frame(hw::kForkHeightPdoId, {0x0E, 0x4E, 0, 0, 0, 0}),
      now, owner), hw::FeedbackRouteStatus::kAccepted);
  EXPECT_TRUE(router.snapshot().fork_height.has_value());
}

TEST(FeedbackRouter, WrongBusOrMalformedKnownFrameLatchesOwnerHold)
{
  hw::CanOwnerCore wrong_bus_owner(owner_config());
  hw::FeedbackRouter wrong_bus_router(calibration());
  EXPECT_EQ(wrong_bus_router.observe(
      hw::CanBusRole::kSteering,
      hw::make_frame(hw::kTractionFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0}),
      hw::MonotonicTime{1s}, wrong_bus_owner),
    hw::FeedbackRouteStatus::kRejectedWrongBus);
  EXPECT_TRUE(wrong_bus_owner.core_fault_latched());

  hw::CanOwnerCore malformed_owner(owner_config());
  hw::FeedbackRouter malformed_router(calibration());
  EXPECT_EQ(malformed_router.observe(
      hw::CanBusRole::kDriveLift,
      hw::make_frame(hw::kFaultFeedbackId, {0, 0}),
      hw::MonotonicTime{1s}, malformed_owner),
    hw::FeedbackRouteStatus::kRejectedMalformed);
  EXPECT_TRUE(malformed_owner.core_fault_latched());
}

TEST(FeedbackRouter, UnknownTrafficIsIgnoredButInvalidBusFailsClosed)
{
  hw::CanOwnerCore unknown_owner(owner_config());
  hw::FeedbackRouter unknown_router(calibration());
  EXPECT_EQ(unknown_router.observe(
      hw::CanBusRole::kDriveLift,
      hw::make_frame(0x321, {1, 2, 3}),
      hw::MonotonicTime{1s}, unknown_owner),
    hw::FeedbackRouteStatus::kIgnored);
  EXPECT_FALSE(unknown_owner.core_fault_latched());
  EXPECT_EQ(unknown_router.snapshot().revision, 0U);

  hw::CanOwnerCore invalid_bus_owner(owner_config());
  hw::FeedbackRouter invalid_bus_router(calibration());
  EXPECT_EQ(invalid_bus_router.observe(
      static_cast<hw::CanBusRole>(99),
      hw::make_frame(hw::kTractionFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0}),
      hw::MonotonicTime{1s}, invalid_bus_owner),
    hw::FeedbackRouteStatus::kRejectedWrongBus);
  EXPECT_TRUE(invalid_bus_owner.core_fault_latched());
}

TEST(FeedbackRouter, ActiveControllerFaultPersistsWithoutProcessExit)
{
  hw::CanOwnerCore owner(owner_config());
  hw::FeedbackRouter router(calibration());
  const auto now = hw::MonotonicTime{1s};
  ASSERT_EQ(router.observe(
      hw::CanBusRole::kDriveLift,
      hw::make_frame(hw::kFaultFeedbackId, {1, 0, 0, 0, 0, 0, 0, 0}),
      now, owner), hw::FeedbackRouteStatus::kAccepted);

  hw::OwnerExternalGates gates;
  const auto decision = owner.step(gates, now);
  EXPECT_NE(
    decision.health.persistent_reasons & hw::kControllerFaultActive, 0U);
  EXPECT_TRUE(decision.health.safe_hold);
  EXPECT_FALSE(decision.process_should_exit);
}

TEST(FeedbackRouter, InvalidServiceHeaderCannotRefreshForkHeight)
{
  hw::CanOwnerCore owner(owner_config());
  hw::FeedbackRouter router(calibration());
  EXPECT_EQ(router.observe(
      hw::CanBusRole::kSteering,
      hw::make_frame(hw::kHeightResponseId, {0, 0, 0, 0, 0, 0, 0, 0}),
      hw::MonotonicTime{1s}, owner),
    hw::FeedbackRouteStatus::kRejectedMalformed);
  EXPECT_FALSE(router.snapshot().fork_height.has_value());
  EXPECT_TRUE(owner.core_fault_latched());
}

TEST(FeedbackRouter, HeightFeedbackOnDriveLiftBusFailsClosed)
{
  hw::CanOwnerCore owner(owner_config());
  hw::FeedbackRouter router(calibration());
  EXPECT_EQ(router.observe(
      hw::CanBusRole::kDriveLift,
      hw::make_frame(hw::kForkHeightPdoId, {0x0E, 0x4E, 0, 0, 0, 0}),
      hw::MonotonicTime{1s}, owner),
    hw::FeedbackRouteStatus::kRejectedWrongBus);
  EXPECT_TRUE(owner.core_fault_latched());
  EXPECT_FALSE(router.snapshot().fork_height.has_value());
}
