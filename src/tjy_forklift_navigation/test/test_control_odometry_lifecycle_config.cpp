#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <stdexcept>

#include "geometry_msgs/msg/transform_stamped.hpp"

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_interfaces/msg/hardware_feedback.hpp"
#include "tjy_forklift_navigation/control_odometry_lifecycle_node.hpp"

namespace config = tjy_forklift_config;
namespace navigation = tjy_forklift_navigation;
using namespace std::chrono_literals;

namespace
{

tjy_forklift_interfaces::msg::HardwareFeedback feedback(std::uint64_t revision)
{
  tjy_forklift_interfaces::msg::HardwareFeedback output;
  output.header.frame_id = "base_footprint";
  output.header.stamp.sec = 1;
  output.header.stamp.nanosec = static_cast<std::uint32_t>(revision);
  output.feedback_revision = revision;
  output.health_revision = revision + 100U;
  return output;
}

navigation::ControlOdometryDecision decision(std::uint64_t revision)
{
  navigation::ControlOdometryDecision output;
  output.publish = true;
  output.issue = navigation::ControlOdometryIssue::kNone;
  output.source_feedback_revision = revision;
  output.source_health_revision = revision + 100U;
  return output;
}

}  // namespace

TEST(ControlOdometryLifecycleConfig, DerivesFramesTopicsAndLeaseFromAuthoritativeYaml)
{
  const auto runtime = config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  const auto node = navigation::make_control_odometry_node_config(
    runtime.vehicle, runtime.mission);
  EXPECT_EQ(node.hardware_feedback_topic, "/forklift/hardware/feedback");
  EXPECT_EQ(node.odometry_topic, "/forklift/navigation/odometry");
  EXPECT_EQ(node.status_topic, "/forklift/navigation/odometry_status");
  EXPECT_EQ(node.odom_frame, "odom");
  EXPECT_EQ(node.base_frame, "base_footprint");
  EXPECT_EQ(node.adapter.feedback_timeout, 500ms);
  EXPECT_EQ(node.status_publish_period, 250ms);
  EXPECT_DOUBLE_EQ(node.adapter.effective_wheelbase_m, 0.875911);
  EXPECT_NEAR(
    node.adapter.maximum_steering_angle_rad,
    46.0 * std::acos(-1.0) / 180.0, 1.0e-12);
  EXPECT_DOUBLE_EQ(node.adapter.maximum_wheel_speed_mps,
    runtime.vehicle.motion.maximum_steered_wheel_speed_mps);
}

TEST(ControlOdometryLifecycleConfig, RejectsDuplicateTopicsAndCompetingTfOwnership)
{
  auto runtime = config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  runtime.mission.navigation.runtime.odometry_topic =
    runtime.vehicle.can.owner_ros.safety_gate_topic;
  EXPECT_THROW(
    navigation::make_control_odometry_node_config(runtime.vehicle, runtime.mission),
    std::invalid_argument);

  runtime = config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  runtime.mission.localization.cartographer.provide_odom_frame = false;
  EXPECT_THROW(
    navigation::make_control_odometry_node_config(runtime.vehicle, runtime.mission),
    std::invalid_argument);
}

TEST(ControlOdometryLifecycleConfig, EncodesCartographerPoseAndMeasuredTwistWithoutTfOutput)
{
  const auto runtime = config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  const auto node = navigation::make_control_odometry_node_config(
    runtime.vehicle, runtime.mission);
  navigation::ControlOdometryDecision decision;
  decision.publish = true;
  decision.issue = navigation::ControlOdometryIssue::kNone;
  decision.linear_x_mps = 0.12;
  decision.angular_z_rad_s = -0.03;
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "odom";
  transform.child_frame_id = "base_footprint";
  transform.transform.translation.x = 1.0;
  transform.transform.translation.y = -2.0;
  transform.transform.rotation.w = 1.0;
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 9;
  transform.header.stamp = stamp;
  const auto odometry = navigation::encode_control_odometry(
    decision, transform, stamp, node);
  EXPECT_EQ(odometry.header.frame_id, "odom");
  EXPECT_EQ(odometry.child_frame_id, "base_footprint");
  EXPECT_DOUBLE_EQ(odometry.pose.pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(odometry.pose.pose.position.y, -2.0);
  EXPECT_DOUBLE_EQ(odometry.twist.twist.linear.x, 0.12);
  EXPECT_DOUBLE_EQ(odometry.twist.twist.angular.z, -0.03);
  EXPECT_DOUBLE_EQ(odometry.twist.twist.linear.y, 0.0);
}

TEST(ControlOdometryLifecycleConfig, RefusesMalformedOrMismatchedTransform)
{
  const auto runtime = config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  const auto node = navigation::make_control_odometry_node_config(
    runtime.vehicle, runtime.mission);
  navigation::ControlOdometryDecision decision;
  decision.publish = true;
  decision.issue = navigation::ControlOdometryIssue::kNone;
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "base_footprint";
  transform.transform.rotation.w = 1.0;
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 1;
  transform.header.stamp = stamp;
  EXPECT_THROW(
    navigation::encode_control_odometry(decision, transform, stamp, node),
    std::invalid_argument);
  transform.header.frame_id = "odom";
  transform.transform.rotation.w = 0.0;
  EXPECT_THROW(
    navigation::encode_control_odometry(decision, transform, stamp, node),
    std::invalid_argument);

  transform.header.frame_id = "odom";
  transform.transform.rotation.w = 1.0;
  transform.header.stamp.sec = 2;
  EXPECT_THROW(
    navigation::encode_control_odometry(decision, transform, stamp, node),
    std::invalid_argument);
}

TEST(ControlOdometryPublicationGate, RetriesOneBoundedSampleAndPublishesRevisionOnce)
{
  navigation::ControlOdometryPublicationGate gate(500ms);
  const auto start = navigation::ControlOdometryPublicationGate::TimePoint{} + 1s;
  gate.activate(10U);

  EXPECT_FALSE(gate.offer(feedback(10U), decision(10U), start));
  EXPECT_FALSE(gate.received_after_activation());
  ASSERT_TRUE(gate.offer(feedback(11U), decision(11U), start + 1ms));
  EXPECT_TRUE(gate.received_after_activation());
  ASSERT_NE(gate.pending(start + 100ms), nullptr);
  EXPECT_EQ(gate.pending(start + 100ms)->feedback.feedback_revision, 11U);

  // A newer sample cannot grow the bounded queue while the exact-time TF for
  // revision 11 is still pending.
  EXPECT_FALSE(gate.offer(feedback(12U), decision(12U), start + 101ms));
  ASSERT_NE(gate.pending(start + 200ms), nullptr);
  EXPECT_EQ(gate.pending(start + 200ms)->feedback.feedback_revision, 11U);
  EXPECT_TRUE(gate.mark_published(11U, start + 200ms));
  EXPECT_EQ(gate.last_published_feedback_revision(), 11U);
  EXPECT_TRUE(gate.publication_fresh(start + 699ms));
  EXPECT_FALSE(gate.publication_fresh(start + 700ms));

  EXPECT_FALSE(gate.offer(feedback(11U), decision(11U), start + 201ms));
  EXPECT_TRUE(gate.offer(feedback(12U), decision(12U), start + 202ms));
  EXPECT_TRUE(gate.mark_published(12U, start + 203ms));
  EXPECT_FALSE(gate.offer(feedback(12U), decision(12U), start + 204ms));
  EXPECT_FALSE(gate.fault_latched());
}

TEST(ControlOdometryPublicationGate, DropsExpiredPendingAndRequiresPostActivationSample)
{
  navigation::ControlOdometryPublicationGate gate(500ms);
  const auto start = navigation::ControlOdometryPublicationGate::TimePoint{} + 1s;
  gate.activate(20U);
  ASSERT_TRUE(gate.offer(feedback(21U), decision(21U), start));
  EXPECT_EQ(gate.pending(start + 499ms)->feedback.feedback_revision, 21U);
  EXPECT_EQ(gate.pending(start + 500ms), nullptr);
  EXPECT_FALSE(gate.publication_fresh(start + 500ms));

  gate.deactivate();
  EXPECT_FALSE(gate.offer(feedback(22U), decision(22U), start + 501ms));
  gate.activate(22U);
  EXPECT_FALSE(gate.offer(feedback(22U), decision(22U), start + 502ms));
  EXPECT_FALSE(gate.received_after_activation());
  EXPECT_TRUE(gate.offer(feedback(23U), decision(23U), start + 503ms));
  EXPECT_TRUE(gate.received_after_activation());
}

TEST(ControlOdometryPublicationGate, MalformedBindingOrClockRegressionFailsClosed)
{
  navigation::ControlOdometryPublicationGate malformed(500ms);
  const auto start = navigation::ControlOdometryPublicationGate::TimePoint{} + 2s;
  malformed.activate(0U);
  auto mismatched = decision(1U);
  mismatched.source_health_revision = 999U;
  EXPECT_FALSE(malformed.offer(feedback(1U), mismatched, start));
  EXPECT_TRUE(malformed.fault_latched());

  navigation::ControlOdometryPublicationGate regressed(500ms);
  regressed.activate(0U);
  ASSERT_TRUE(regressed.offer(feedback(1U), decision(1U), start));
  EXPECT_EQ(regressed.pending(start - 1ms), nullptr);
  EXPECT_TRUE(regressed.fault_latched());
}
