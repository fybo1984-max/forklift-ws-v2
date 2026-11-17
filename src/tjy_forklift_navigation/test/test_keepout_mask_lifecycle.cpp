#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <thread>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_interfaces/msg/mission_keepout_state.hpp"
#include "tjy_forklift_interfaces/msg/navigation_keepout_status.hpp"
#include "tjy_forklift_navigation/keepout_mask_lifecycle_node.hpp"

namespace navigation = tjy_forklift_navigation;
namespace interfaces = tjy_forklift_interfaces::msg;
using namespace std::chrono_literals;

namespace
{

template<typename Predicate>
bool spin_until(
  rclcpp::executors::SingleThreadedExecutor & executor,
  Predicate predicate, std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    if (predicate()) {return true;}
    std::this_thread::sleep_for(5ms);
  }
  executor.spin_some();
  return predicate();
}

nav2_msgs::msg::Costmap raw_costmap(
  const nav_msgs::msg::OccupancyGrid & mask,
  const builtin_interfaces::msg::Time & evidence_time)
{
  nav2_msgs::msg::Costmap output;
  output.header.frame_id = mask.header.frame_id;
  // Match the installed Humble publisher: header.stamp is valid while
  // metadata.update_time remains zero.
  output.header.stamp = evidence_time;
  output.metadata.resolution = mask.info.resolution;
  output.metadata.size_x = mask.info.width;
  output.metadata.size_y = mask.info.height;
  output.metadata.origin = mask.info.origin;
  output.data.reserve(mask.data.size());
  for (const auto value : mask.data) {
    output.data.push_back(value == 100 ? 254U : 0U);
  }
  return output;
}

}  // namespace

TEST(KeepoutMaskLifecycle, WaitsForAppliedGlobalCostmapAndRevokesStaleState)
{
  int argc = 0;
  char ** argv = nullptr;
  rclcpp::init(argc, argv);
  auto runtime = tjy_forklift_config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  auto & keepout = runtime.mission.navigation.keepout;
  keepout.enabled = true;
  // Keep the stale-map fixture bounded independently of the field lease.
  keepout.global_costmap_timeout_s = 1.5;
  keepout.station_1_polygon = {
    {2.2, 0.2}, {3.8, 0.2}, {3.8, 1.8}, {2.2, 1.8}};
  keepout.station_2_polygon = {
    {0.2, 0.2}, {1.8, 0.2}, {1.8, 1.8}, {0.2, 1.8}};
  keepout.station_3_polygon = {
    {2.2, 2.2}, {3.8, 2.2}, {3.8, 3.8}, {2.2, 3.8}};

  auto node = std::make_shared<navigation::KeepoutMaskLifecycleNode>(runtime.mission);
  auto peer = std::make_shared<rclcpp::Node>("keepout_lifecycle_test_peer");
  const auto durable_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  auto map_publisher = peer->create_publisher<nav_msgs::msg::OccupancyGrid>(
    runtime.mission.navigation.map_topic, durable_qos);
  auto state_publisher = peer->create_publisher<interfaces::MissionKeepoutState>(
    keepout.state_topic, durable_qos);
  auto costmap_publisher = peer->create_publisher<nav2_msgs::msg::Costmap>(
    keepout.global_costmap_topic, durable_qos);
  std::optional<nav_msgs::msg::OccupancyGrid> latest_mask;
  std::optional<interfaces::NavigationKeepoutStatus> latest_status;
  auto mask_subscription = peer->create_subscription<nav_msgs::msg::OccupancyGrid>(
    keepout.mask_topic, durable_qos,
    [&latest_mask](nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) {
      latest_mask = *message;
    });
  auto status_subscription = peer->create_subscription<interfaces::NavigationKeepoutStatus>(
    keepout.status_topic, durable_qos,
    [&latest_status](interfaces::NavigationKeepoutStatus::ConstSharedPtr message) {
      latest_status = *message;
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(peer);
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  CallbackReturn callback = CallbackReturn::ERROR;
  static_cast<void>(node->configure(callback));
  ASSERT_EQ(callback, CallbackReturn::SUCCESS);
  callback = CallbackReturn::ERROR;
  static_cast<void>(node->activate(callback));
  ASSERT_EQ(callback, CallbackReturn::SUCCESS);

  nav_msgs::msg::OccupancyGrid map;
  map.header.frame_id = "map";
  map.info.resolution = 1.0F;
  map.info.width = 4U;
  map.info.height = 4U;
  map.info.origin.orientation.w = 1.0;
  map.data.assign(16U, 0);
  interfaces::MissionKeepoutState state;
  state.header.frame_id = "map";
  state.task_epoch = 1U;
  state.mission_revision = 1U;
  state.station_1_pickup_reserved = true;
  state.station_2_occupied = true;
  map_publisher->publish(map);
  state_publisher->publish(state);

  ASSERT_TRUE(spin_until(executor, [&latest_mask]() {
      return latest_mask.has_value();
    }, 500ms));
  ASSERT_TRUE(latest_status.has_value());
  EXPECT_FALSE(latest_status->ready);
  EXPECT_NE(latest_status->issue_mask & navigation::kKeepoutRuntimeMaskUnapplied, 0U);

  const auto occupied_mask = *latest_mask;
  std::size_t occupied_index = 0U;
  while (occupied_index < occupied_mask.data.size() &&
    occupied_mask.data[occupied_index] != 100)
  {
    ++occupied_index;
  }
  ASSERT_LT(occupied_index, occupied_mask.data.size());

  // 回调顺序不能代替Nav2应用证明：与mask同时刻的旧raw快照不得放行。
  auto costmap = raw_costmap(occupied_mask, occupied_mask.header.stamp);
  costmap_publisher->publish(costmap);
  ASSERT_TRUE(spin_until(executor, [&latest_status]() {
      return latest_status.has_value() && !latest_status->ready &&
             (latest_status->issue_mask & navigation::kKeepoutRuntimeCostmapMissing) == 0U;
    }, 500ms));
  EXPECT_NE(latest_status->issue_mask & navigation::kKeepoutRuntimeMaskUnapplied, 0U);

  std::this_thread::sleep_for(2ms);
  state_publisher->publish(state);
  costmap = raw_costmap(occupied_mask, peer->now());
  costmap_publisher->publish(costmap);
  ASSERT_TRUE(spin_until(executor, [&latest_status]() {
      return latest_status.has_value() && latest_status->ready;
    }, 500ms));
  EXPECT_EQ(latest_status->issue_mask, navigation::kKeepoutRuntimeNone);

  // ready不是一次性锁存；后续raw快照丢失lethal禁区必须立即撤销。
  std::this_thread::sleep_for(2ms);
  auto missing_keepout = raw_costmap(occupied_mask, peer->now());
  missing_keepout.data[occupied_index] = 0U;
  costmap_publisher->publish(missing_keepout);
  ASSERT_TRUE(spin_until(executor, [&latest_status]() {
      return latest_status.has_value() && !latest_status->ready &&
             (latest_status->issue_mask & navigation::kKeepoutRuntimeMaskUnapplied) != 0U;
    }, 500ms));

  std::this_thread::sleep_for(2ms);
  state_publisher->publish(state);
  costmap = raw_costmap(occupied_mask, peer->now());
  costmap_publisher->publish(costmap);
  ASSERT_TRUE(spin_until(executor, [&latest_status]() {
      return latest_status.has_value() && latest_status->ready;
    }, 500ms));

  // 同一任务内只推进revision、禁区内容未改变时，可复用已经核验的costmap内容；
  // 不应因为任务状态心跳更新而制造一次没有安全收益的停车窗口。
  const auto revision_only_mask_revision = latest_status->mask_revision;
  state.mission_revision = 2U;
  state_publisher->publish(state);
  ASSERT_TRUE(spin_until(executor, [&latest_status, revision_only_mask_revision]() {
      return latest_status.has_value() && latest_status->mission_revision == 2U &&
             latest_status->mask_revision > revision_only_mask_revision &&
             latest_status->ready;
    }, 500ms));

  // 清除mask后必须有新的costmap回执；普通障碍仍交给Nav2处理。
  const auto old_mask_revision = latest_status->mask_revision;
  state.mission_revision = 3U;
  state.station_2_occupied = false;
  state_publisher->publish(state);
  ASSERT_TRUE(spin_until(executor, [&latest_status, old_mask_revision]() {
      return latest_status.has_value() && latest_status->mission_revision == 3U &&
             latest_status->mask_revision > old_mask_revision && !latest_status->ready;
    }, 500ms));
  ASSERT_TRUE(spin_until(executor, [&latest_mask, occupied_index]() {
      return latest_mask.has_value() && latest_mask->data[occupied_index] == 0;
    }, 500ms));

  std::this_thread::sleep_for(2ms);
  auto old_zone_residue = raw_costmap(*latest_mask, peer->now());
  old_zone_residue.data[occupied_index] = 254U;
  costmap_publisher->publish(old_zone_residue);
  ASSERT_TRUE(spin_until(executor, [&latest_status]() {
      return latest_status.has_value() && latest_status->mission_revision == 3U &&
             latest_status->ready;
    }, 500ms));

  std::this_thread::sleep_for(2ms);
  state_publisher->publish(state);
  costmap = raw_costmap(*latest_mask, peer->now());
  costmap_publisher->publish(costmap);
  ASSERT_TRUE(spin_until(executor, [&latest_status]() {
      return latest_status.has_value() && latest_status->mission_revision == 3U &&
             latest_status->ready;
    }, 500ms));

  // 新任务epoch即使占用内容相同，也必须等待本次mask之后的新costmap回执；
  // 旧任务的已应用状态不能跨任务身份复用。
  const auto previous_task_mask_revision = latest_status->mask_revision;
  state.task_epoch = 2U;
  state.mission_revision = 1U;
  state_publisher->publish(state);
  ASSERT_TRUE(spin_until(executor, [&latest_status, previous_task_mask_revision]() {
      return latest_status.has_value() && latest_status->task_epoch == 2U &&
             latest_status->mask_revision > previous_task_mask_revision &&
             !latest_status->ready &&
             (latest_status->issue_mask & navigation::kKeepoutRuntimeMaskUnapplied) != 0U;
    }, 500ms));

  std::this_thread::sleep_for(2ms);
  state_publisher->publish(state);
  costmap = raw_costmap(*latest_mask, peer->now());
  costmap_publisher->publish(costmap);
  ASSERT_TRUE(spin_until(executor, [&latest_status]() {
      return latest_status.has_value() && latest_status->task_epoch == 2U &&
             latest_status->ready;
    }, 500ms));

  ASSERT_TRUE(spin_until(executor, [&latest_status]() {
      return latest_status.has_value() && !latest_status->ready &&
             (latest_status->issue_mask & navigation::kKeepoutRuntimeStateStale) != 0U;
    }, 800ms));

  // Repeated state heartbeats must not renew cached costmap content. Once
  // its lease expires, keep PARK until a new source-stamped map arrives.
  const auto map_deadline = std::chrono::steady_clock::now() + 1800ms;
  while (std::chrono::steady_clock::now() < map_deadline) {
    state_publisher->publish(state);
    executor.spin_some();
    std::this_thread::sleep_for(50ms);
  }
  ASSERT_TRUE(spin_until(executor, [&latest_status]() {
      return latest_status.has_value() && !latest_status->ready &&
             (latest_status->issue_mask & navigation::kKeepoutRuntimeCostmapStale) != 0U;
    }, 300ms));
  state_publisher->publish(state);
  costmap_publisher->publish(raw_costmap(*latest_mask, peer->now()));
  ASSERT_TRUE(spin_until(executor, [&latest_status]() {
      return latest_status.has_value() && latest_status->ready;
    }, 500ms));

  executor.remove_node(peer);
  executor.remove_node(node->get_node_base_interface());
  rclcpp::shutdown();
  (void)mask_subscription;
  (void)status_subscription;
}
