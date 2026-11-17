#include <gtest/gtest.h>

#include <memory>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>

#include "tjy_forklift_sensors/d435i_precision_observation_lifecycle_node.hpp"

namespace
{

using CallbackReturn =
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using Node = tjy_forklift_sensors::D435iPrecisionObservationLifecycleNode;

class D435iPrecisionObservationLifecycleNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      int argc = 0;
      char ** argv = nullptr;
      rclcpp::init(argc, argv);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

TEST_F(
  D435iPrecisionObservationLifecycleNodeTest,
  PendingFieldGatesCreateNoInterfacesAndSurviveReconfigure)
{
  auto sensors =
    tjy_forklift_sensors::parse_sensor_configuration_file(TJY_SENSOR_CONFIG_PATH);
  sensors.d435i.precision_docking_enabled = false;
  auto node = std::make_shared<Node>(std::move(sensors));

  CallbackReturn callback = CallbackReturn::ERROR;
  static_cast<void>(node->configure(callback));
  ASSERT_EQ(CallbackReturn::SUCCESS, callback);
  EXPECT_TRUE(node->get_publishers_info_by_topic(
      "/forklift/perception/precision_geometry_observation").empty());
  EXPECT_TRUE(node->get_subscriptions_info_by_topic(
      "/forklift/perception/pallet_face_observation").empty());

  callback = CallbackReturn::SUCCESS;
  static_cast<void>(node->activate(callback));
  EXPECT_EQ(CallbackReturn::FAILURE, callback);

  callback = CallbackReturn::ERROR;
  static_cast<void>(node->cleanup(callback));
  ASSERT_EQ(CallbackReturn::SUCCESS, callback);
  callback = CallbackReturn::ERROR;
  static_cast<void>(node->configure(callback));
  EXPECT_EQ(CallbackReturn::SUCCESS, callback);
  EXPECT_TRUE(node->get_publishers_info_by_topic(
      "/forklift/perception/precision_geometry_observation").empty());
}

}  // namespace
