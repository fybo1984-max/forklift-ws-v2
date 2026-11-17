#include <gtest/gtest.h>

#include <memory>
#include <optional>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_hardware/hardware_runtime_config.hpp"
#include "tjy_forklift_hardware/set_fork_height_lifecycle_node.hpp"

namespace
{

namespace hw = tjy_forklift_hardware;
using CallbackReturn =
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class InertOwner final : public hw::SetForkHeightOwnerBackend
{
public:
  bool submit_heartbeat(const hw::SetForkHeightIntentHeartbeat &) override
  {
    return false;
  }

  void request_hold(hw::OwnerDockingActionIdentity) noexcept override {}

  bool release_action(hw::OwnerDockingActionIdentity) noexcept override
  {
    return true;
  }

  std::optional<hw::SetForkHeightOwnerObservation> take_observation() noexcept override
  {
    return std::nullopt;
  }
};

class SetForkHeightLifecycleNodeTest : public ::testing::Test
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

  static std::pair<hw::HardwareRuntimeConfig,
    tjy_forklift_config::MissionConfiguration> config(bool enabled)
  {
    auto hardware = hw::make_hardware_runtime_config(
      tjy_forklift_config::parse_vehicle_configuration_file(
        TJY_VEHICLE_CONFIG_PATH));
    auto mission = tjy_forklift_config::parse_mission_configuration_file(
      TJY_MISSION_CONFIG_PATH);
    mission.docking_runtime.enabled = enabled;
    return {std::move(hardware), std::move(mission)};
  }

  static bool has_set_fork_action_service(
    const std::shared_ptr<hw::SetForkHeightLifecycleNode> & node)
  {
    for (const auto & entry : node->get_service_names_and_types()) {
      if (entry.first.find("/forklift/set_fork_height/_action/") !=
        std::string::npos)
      {
        return true;
      }
    }
    return false;
  }
};

TEST_F(SetForkHeightLifecycleNodeTest, DisabledYamlCreatesNoActionEndpoint)
{
  auto [hardware, mission] = config(false);
  auto node = std::make_shared<hw::SetForkHeightLifecycleNode>(
    hardware, mission, std::make_shared<InertOwner>());
  CallbackReturn callback = CallbackReturn::ERROR;
  static_cast<void>(node->configure(callback));
  EXPECT_EQ(CallbackReturn::SUCCESS, callback);
  EXPECT_FALSE(has_set_fork_action_service(node));
  callback = CallbackReturn::SUCCESS;
  static_cast<void>(node->activate(callback));
  EXPECT_EQ(CallbackReturn::FAILURE, callback);
}

TEST_F(SetForkHeightLifecycleNodeTest, EnabledYamlWithoutOwnerFailsBeforeEndpoint)
{
  auto [hardware, mission] = config(true);
  auto node = std::make_shared<hw::SetForkHeightLifecycleNode>(hardware, mission);
  CallbackReturn callback = CallbackReturn::SUCCESS;
  static_cast<void>(node->configure(callback));
  EXPECT_EQ(CallbackReturn::FAILURE, callback);
  EXPECT_FALSE(has_set_fork_action_service(node));
}

TEST_F(SetForkHeightLifecycleNodeTest, InjectedOwnerRequiresExplicitLifecycle)
{
  auto [hardware, mission] = config(true);
  auto node = std::make_shared<hw::SetForkHeightLifecycleNode>(
    hardware, mission, std::make_shared<InertOwner>());
  CallbackReturn callback = CallbackReturn::ERROR;
  static_cast<void>(node->configure(callback));
  ASSERT_EQ(CallbackReturn::SUCCESS, callback);
  EXPECT_TRUE(has_set_fork_action_service(node));
  callback = CallbackReturn::ERROR;
  static_cast<void>(node->activate(callback));
  EXPECT_EQ(CallbackReturn::SUCCESS, callback);
  callback = CallbackReturn::ERROR;
  static_cast<void>(node->deactivate(callback));
  EXPECT_EQ(CallbackReturn::SUCCESS, callback);
}

TEST_F(SetForkHeightLifecycleNodeTest, CapabilityMayBeStagedOnlyAfterActivation)
{
  auto [hardware, mission] = config(true);
  auto node = std::make_shared<hw::SetForkHeightLifecycleNode>(
    hardware, mission, std::make_shared<InertOwner>());
  const hw::SetForkHeightOwnerAuthorityBinding binding{{10U, 4U}, 100U, 200U};
  EXPECT_FALSE(node->bind_owner_authority(binding, {}));

  CallbackReturn callback = CallbackReturn::ERROR;
  static_cast<void>(node->configure(callback));
  ASSERT_EQ(CallbackReturn::SUCCESS, callback);
  callback = CallbackReturn::ERROR;
  static_cast<void>(node->activate(callback));
  ASSERT_EQ(CallbackReturn::SUCCESS, callback);

  const auto now = hw::SetForkHeightActionRuntime::Clock::now();
  EXPECT_TRUE(node->bind_owner_authority(binding, now));
  EXPECT_TRUE(node->bind_owner_authority(binding, now));
  auto conflicting = binding;
  ++conflicting.authority_token;
  EXPECT_FALSE(node->bind_owner_authority(conflicting, now));
}

}  // namespace
