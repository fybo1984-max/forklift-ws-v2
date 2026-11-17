#include <chrono>
#include <stdexcept>

#include <gtest/gtest.h>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_interfaces/msg/hardware_feedback.hpp"
#include "tjy_forklift_interfaces/msg/navigation_keepout_status.hpp"
#include "tjy_forklift_interfaces/msg/navigation_odometry_status.hpp"
#include "tjy_forklift_interfaces/msg/vehicle_intent.hpp"
#include "tjy_forklift_navigation/twist_intent_lifecycle_node.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace config = tjy_forklift_config;
namespace interfaces = tjy_forklift_interfaces::msg;
namespace navigation = tjy_forklift_navigation;
namespace sensors = tjy_forklift_sensors;
using namespace std::chrono_literals;

namespace
{

builtin_interfaces::msg::Time stamp(std::int32_t seconds, std::uint32_t nanos = 0U)
{
  builtin_interfaces::msg::Time output;
  output.sec = seconds;
  output.nanosec = nanos;
  return output;
}

sensor_msgs::msg::LaserScan c32_scan(
  const builtin_interfaces::msg::Time & source_stamp,
  const std::string & frame = "c32_ground_scan")
{
  sensor_msgs::msg::LaserScan output;
  output.header.frame_id = frame;
  output.header.stamp = source_stamp;
  return output;
}

interfaces::NavigationOdometryStatus odometry_status(
  std::uint64_t status_revision, bool valid,
  std::uint32_t reason = interfaces::NavigationOdometryStatus::REASON_NONE)
{
  interfaces::NavigationOdometryStatus output;
  output.header.frame_id = "base_footprint";
  output.valid = valid;
  output.reason_mask = reason;
  output.source_feedback_revision = 10U;
  output.source_health_revision = 20U;
  output.status_revision = status_revision;
  return output;
}

interfaces::NavigationKeepoutStatus keepout_status(
  std::uint64_t task_epoch, std::uint64_t mission_revision,
  std::uint64_t mask_revision, bool ready, std::uint32_t issue_mask)
{
  interfaces::NavigationKeepoutStatus output;
  output.header.frame_id = "map";
  output.task_epoch = task_epoch;
  output.mission_revision = mission_revision;
  output.mask_revision = mask_revision;
  output.ready = ready;
  output.issue_mask = issue_mask;
  return output;
}

}  // namespace

TEST(TwistIntentLifecycleConfig, DerivesOnlyFromTypedYamlConfiguration)
{
  const auto runtime = config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  const auto sensor_config = sensors::parse_sensor_configuration_file(
    TJY_SENSOR_CONFIG_PATH);
  const auto node = navigation::make_twist_intent_node_config(
    runtime.vehicle, runtime.mission, sensor_config);

  EXPECT_EQ(node.cmd_vel_topic, "/forklift/navigation/cmd_vel");
  EXPECT_EQ(node.vehicle_intent_topic, "/forklift/hardware/vehicle_intent");
  EXPECT_EQ(node.hardware_feedback_topic, "/forklift/hardware/feedback");
  EXPECT_EQ(node.odometry_status_topic, "/forklift/navigation/odometry_status");
  EXPECT_EQ(node.c32_scan_topic, "/scan");
  EXPECT_EQ(node.c32_scan_frame, "c32_ground_scan");
  // 现场9 Hz C32链路的正常峰值已到293 ms；生产参数按实测放宽到600 ms。
  EXPECT_EQ(node.c32_scan_timeout, std::chrono::milliseconds(600));
  EXPECT_TRUE(node.keepout_required);
  EXPECT_EQ(node.keepout_status_topic, "/forklift/navigation/keepout_status");
  EXPECT_EQ(node.keepout_frame, "map");
  EXPECT_EQ(node.publish_period, std::chrono::milliseconds(50));
  EXPECT_EQ(node.odometry_status_timeout, std::chrono::milliseconds(500));
  EXPECT_EQ(node.policy.command_timeout, std::chrono::milliseconds(200));
  EXPECT_DOUBLE_EQ(node.policy.maximum_linear_speed_mps, runtime.vehicle.motion.cruise_speed_mps);
  EXPECT_DOUBLE_EQ(node.policy.maximum_wheel_speed_mps,
    runtime.vehicle.motion.maximum_traction_demand *
    runtime.vehicle.motion.traction_feedback_speed_per_rpm_mps);
  EXPECT_DOUBLE_EQ(node.policy.effective_wheelbase_m, 0.875911);
  EXPECT_DOUBLE_EQ(
    node.policy.minimum_nonzero_wheel_speed_mps,
    static_cast<double>(runtime.vehicle.motion.minimum_nonzero_traction_demand) *
    runtime.vehicle.motion.traction_feedback_speed_per_rpm_mps);
}

TEST(TwistIntentLifecycleConfig, C32ScanLeaseChecksSourceAndReceiptAndRecovers)
{
  navigation::C32ScanInbox inbox("c32_ground_scan", 300ms);
  const auto start = navigation::C32ScanInbox::TimePoint{} + 1000s;

  EXPECT_FALSE(inbox.permits_motion(start));
  ASSERT_TRUE(inbox.observe(
      c32_scan(stamp(99, 900000000U)), stamp(100), start));
  EXPECT_TRUE(inbox.permits_motion(start + 199ms));
  EXPECT_FALSE(inbox.permits_motion(start + 200ms));

  // 短时断流或坏帧只撤销许可；新鲜且递增的C32帧到达后自动恢复。
  EXPECT_FALSE(inbox.observe(
      c32_scan(stamp(100, 100000000U), "wrong_frame"),
      stamp(100, 100000000U), start + 201ms));
  EXPECT_FALSE(inbox.permits_motion(start + 201ms));
  EXPECT_TRUE(inbox.observe(
      c32_scan(stamp(100, 200000000U)),
      stamp(100, 200000000U), start + 202ms));
  EXPECT_TRUE(inbox.permits_motion(start + 203ms));

  EXPECT_FALSE(inbox.observe(
      c32_scan(stamp(100, 100000000U)),
      stamp(100, 300000000U), start + 204ms));
  EXPECT_FALSE(inbox.permits_motion(start + 204ms));
  EXPECT_TRUE(inbox.observe(
      c32_scan(stamp(100, 400000000U)),
      stamp(100, 400000000U), start + 205ms));
  EXPECT_TRUE(inbox.permits_motion(start + 206ms));
}

TEST(TwistIntentLifecycleConfig, KeepoutStatusHoldsExpiresAndRecoversWithoutFault)
{
  navigation::NavigationKeepoutStatusInbox inbox(true, "map", 500ms);
  const auto start = navigation::NavigationKeepoutStatusInbox::TimePoint{} + 1s;
  EXPECT_FALSE(inbox.permits_motion(start));

  // 配置期尚无Mission事实是正常等待，不应变成永久故障。
  EXPECT_TRUE(inbox.observe(keepout_status(0U, 0U, 0U, false, 1U), start + 1ms));
  EXPECT_FALSE(inbox.permits_motion(start + 2ms));
  EXPECT_FALSE(inbox.fault_latched());

  EXPECT_TRUE(inbox.observe(keepout_status(3U, 7U, 1U, true, 0U), start + 3ms));
  EXPECT_TRUE(inbox.permits_motion(start + 502ms));
  EXPECT_FALSE(inbox.permits_motion(start + 503ms));

  EXPECT_TRUE(inbox.observe(keepout_status(3U, 7U, 1U, false, 8U), start + 504ms));
  EXPECT_FALSE(inbox.permits_motion(start + 505ms));
  EXPECT_TRUE(inbox.observe(keepout_status(3U, 7U, 1U, true, 0U), start + 506ms));
  EXPECT_TRUE(inbox.permits_motion(start + 507ms));
  EXPECT_TRUE(inbox.observe(keepout_status(3U, 7U, 5U, true, 0U), start + 508ms));
  // Keepout进程重启后本地计数可回到1，同一持久任务身份仍可恢复。
  EXPECT_TRUE(inbox.observe(keepout_status(3U, 7U, 1U, true, 0U), start + 509ms));
  EXPECT_TRUE(inbox.permits_motion(start + 510ms));
  EXPECT_FALSE(inbox.fault_latched());
}

TEST(TwistIntentLifecycleConfig, KeepoutStatusRegressionOrContradictionLatchesFault)
{
  const auto start = navigation::NavigationKeepoutStatusInbox::TimePoint{} + 1s;
  navigation::NavigationKeepoutStatusInbox regression(true, "map", 500ms);
  ASSERT_TRUE(regression.observe(
      keepout_status(4U, 9U, 2U, true, 0U), start));
  EXPECT_FALSE(regression.observe(
      keepout_status(4U, 8U, 1U, true, 0U), start + 1ms));
  EXPECT_TRUE(regression.fault_latched());

  navigation::NavigationKeepoutStatusInbox contradiction(true, "map", 500ms);
  EXPECT_FALSE(contradiction.observe(
      keepout_status(1U, 1U, 1U, true, 2U), start));
  EXPECT_TRUE(contradiction.fault_latched());

  navigation::NavigationKeepoutStatusInbox disabled(false, "map", 500ms);
  EXPECT_TRUE(disabled.permits_motion(start));
}

TEST(TwistIntentLifecycleConfig, OdometryStatusLeaseHoldsAndRecoversWithoutReplay)
{
  navigation::NavigationOdometryStatusInbox inbox("base_footprint", 500ms);
  const auto start = navigation::NavigationOdometryStatusInbox::TimePoint{} + 1s;
  EXPECT_FALSE(inbox.permits_motion(start));

  const auto held = odometry_status(
    1U, false, interfaces::NavigationOdometryStatus::REASON_TF_UNAVAILABLE);
  EXPECT_TRUE(inbox.observe(held, start + 1ms));
  EXPECT_FALSE(inbox.permits_motion(start + 2ms));

  const auto recovered = odometry_status(2U, true);
  EXPECT_TRUE(inbox.observe(recovered, start + 3ms));
  EXPECT_TRUE(inbox.permits_motion(start + 502ms));
  EXPECT_FALSE(inbox.permits_motion(start + 503ms));
  EXPECT_FALSE(inbox.fault_latched());
}

TEST(TwistIntentLifecycleConfig, OdometryStatusContradictionOrRegressionLatchesFault)
{
  const auto start = navigation::NavigationOdometryStatusInbox::TimePoint{} + 1s;
  navigation::NavigationOdometryStatusInbox contradiction("base_footprint", 500ms);
  auto malformed = odometry_status(1U, true);
  malformed.reason_mask = interfaces::NavigationOdometryStatus::REASON_HARDWARE_HEALTH;
  EXPECT_FALSE(contradiction.observe(malformed, start));
  EXPECT_TRUE(contradiction.fault_latched());

  navigation::NavigationOdometryStatusInbox regression("base_footprint", 500ms);
  ASSERT_TRUE(regression.observe(odometry_status(2U, true), start));
  EXPECT_FALSE(regression.observe(odometry_status(1U, true), start + 1ms));
  EXPECT_TRUE(regression.fault_latched());
  EXPECT_FALSE(regression.permits_motion(start + 2ms));
}

TEST(TwistIntentLifecycleConfig, RepeatedValidOdometryRevisionRenewsFreshness)
{
  const auto start = navigation::NavigationOdometryStatusInbox::TimePoint{} + 1s;
  navigation::NavigationOdometryStatusInbox inbox("base_footprint", 500ms);
  const auto unchanged = odometry_status(7U, true);

  ASSERT_TRUE(inbox.observe(unchanged, start));
  EXPECT_TRUE(inbox.permits_motion(start + 399ms));
  // status_revision表示状态内容变化，不是发布计数。健康静止期间相同revision
  // 的心跳必须续租，不能要求一次虚假的状态变化才能允许导航。
  ASSERT_TRUE(inbox.observe(unchanged, start + 400ms));
  EXPECT_TRUE(inbox.permits_motion(start + 899ms));
  EXPECT_FALSE(inbox.fault_latched());
}

TEST(TwistIntentLifecycleConfig, DecodesOnlySoleOwnerAcknowledgement)
{
  interfaces::HardwareFeedback feedback;
  EXPECT_FALSE(navigation::decode_owner_authority_ack(feedback).has_value());

  feedback.authority_ack_valid = true;
  feedback.accepted_authority_epoch = 8U;
  feedback.accepted_authority = interfaces::HardwareFeedback::AUTHORITY_NAVIGATION;
  EXPECT_EQ(
    navigation::decode_owner_authority_ack(feedback),
    navigation::IntentAuthority::kNavigation);

  feedback.accepted_authority = interfaces::HardwareFeedback::AUTHORITY_DOCKING;
  EXPECT_EQ(
    navigation::decode_owner_authority_ack(feedback),
    navigation::IntentAuthority::kOther);
  feedback.accepted_authority = 99U;
  EXPECT_FALSE(navigation::decode_owner_authority_ack(feedback).has_value());
}

TEST(TwistIntentLifecycleConfig, EncodesParkWithoutSmuggledMotionFields)
{
  const navigation::NavigationIntent intent{true, true, 4U, 9U, 1.0, 2.0, 7U};
  const auto message = navigation::encode_navigation_intent(intent);
  EXPECT_EQ(message.source, interfaces::VehicleIntent::SOURCE_NAVIGATION);
  EXPECT_EQ(message.kind, interfaces::VehicleIntent::KIND_PARK);
  EXPECT_EQ(message.authority_epoch, 4U);
  EXPECT_EQ(message.sequence, 9U);
  EXPECT_DOUBLE_EQ(message.linear_x_mps, 0.0);
  EXPECT_DOUBLE_EQ(message.angular_z_rad_s, 0.0);
}

TEST(TwistIntentLifecycleConfig, RejectsLeaseInversion)
{
  auto runtime = config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  const auto sensor_config = sensors::parse_sensor_configuration_file(
    TJY_SENSOR_CONFIG_PATH);
  runtime.mission.navigation.runtime.cmd_vel_timeout_s =
    runtime.vehicle.can.intent_timeout_s;
  EXPECT_THROW(
    navigation::make_twist_intent_node_config(
      runtime.vehicle, runtime.mission, sensor_config),
    std::invalid_argument);
}

TEST(TwistIntentLifecycleConfig, OrdinaryPlanningBlocksTheSafetyHoldBandForBothLoads)
{
  const auto runtime = tjy_forklift_config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  const auto sensor_config = sensors::parse_sensor_configuration_file(TJY_SENSOR_CONFIG_PATH);
  const auto node = navigation::make_twist_intent_node_config(
    runtime.vehicle, runtime.mission, sensor_config);
  const auto inside = [](const auto & shape, double x, double y) {
      return x >= shape[0].x_m && x <= shape[2].x_m &&
             y >= shape[0].y_m && y <= shape[2].y_m;
    };
  // A side obstacle 30 cm beyond the physical loaded outline was outside the
  // old 5 cm planning padding, yet would hold Safety at its 40 cm threshold.
  EXPECT_TRUE(inside(node.loaded_planning_footprint, 0.0, 0.68 + 0.30));
  EXPECT_TRUE(inside(node.loaded_planning_footprint, 1.111940 + 0.55, 0.0));
  // The available corridor must depend on the authoritative load, rather than
  // penalizing the empty returns with a permanently loaded vehicle outline.
  EXPECT_FALSE(inside(node.empty_planning_footprint, 0.0, 1.10));
  EXPECT_TRUE(inside(node.loaded_planning_footprint, 0.0, 1.10));
  EXPECT_FALSE(inside(node.loaded_planning_footprint, 0.0, 0.68 + 0.56));
  // The standard costmap filters now allow a narrow field independently of
  // the complete planning polygon. Runtime load projection must still work.
  auto narrow_field = runtime.mission;
  narrow_field.navigation.nav2.inflation_radius_m = 0.80;
  EXPECT_NO_THROW(navigation::make_twist_intent_node_config(
      runtime.vehicle, narrow_field, sensor_config));
}

TEST(TwistIntentLifecycleConfig, MissingStaleOrRegressedLoadNeverShrinksPlanningFootprint)
{
  sensors::C32MissionLoadInbox inbox("base_footprint", 250ms);
  const auto start = std::chrono::steady_clock::time_point(1s);
  EXPECT_FALSE(navigation::navigation_uses_empty_footprint(inbox.evaluate(start)));
  interfaces::MissionLoadState load;
  load.header.frame_id = "base_footprint";
  load.task_epoch = 2U;
  load.mission_revision = 1U;
  load.load_state = interfaces::MissionLoadState::LOAD_EMPTY;
  ASSERT_TRUE(inbox.observe(load, start + 1ms));
  EXPECT_TRUE(navigation::navigation_uses_empty_footprint(inbox.evaluate(start + 2ms)));
  EXPECT_FALSE(navigation::navigation_uses_empty_footprint(inbox.evaluate(start + 251ms)));
  load.mission_revision = 2U;
  load.load_state = interfaces::MissionLoadState::LOAD_LOADED;
  ASSERT_TRUE(inbox.observe(load, start + 252ms));
  EXPECT_FALSE(navigation::navigation_uses_empty_footprint(inbox.evaluate(start + 253ms)));
  load.mission_revision = 1U;
  load.load_state = interfaces::MissionLoadState::LOAD_EMPTY;
  EXPECT_FALSE(inbox.observe(load, start + 254ms));
  EXPECT_FALSE(navigation::navigation_uses_empty_footprint(inbox.evaluate(start + 255ms)));
  load.task_epoch = 3U;
  ASSERT_TRUE(inbox.observe(load, start + 256ms));
  EXPECT_TRUE(navigation::navigation_uses_empty_footprint(inbox.evaluate(start + 257ms)));
}
