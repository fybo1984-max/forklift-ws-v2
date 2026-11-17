#ifndef TJY_FORKLIFT_BRINGUP__SIMPLE_TASK_NODE_HPP_
#define TJY_FORKLIFT_BRINGUP__SIMPLE_TASK_NODE_HPP_

#include <memory>

#include <rclcpp/node.hpp>

#include "tjy_forklift_bringup/simple_task_plan.hpp"
#include "tjy_forklift_bringup/live_test_envelope_record.hpp"
#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_hardware/can_owner_lifecycle_node.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_bringup
{

std::shared_ptr<rclcpp::Node> make_simple_task_node(
  tjy_forklift_config::RuntimeConfiguration runtime,
  tjy_forklift_sensors::SensorConfiguration sensors,
  tjy_forklift_mission::MissionSnapshot task_snapshot,
  std::shared_ptr<tjy_forklift_hardware::CanOwnerLifecycleNode> owner,
  std::optional<ReviewedPickupRetreat> reviewed = std::nullopt,
  std::optional<ReviewedCarriedPallet> carried_seed = std::nullopt,
  std::optional<ReviewedWithdrawal> withdrawal_review = std::nullopt);

}  // namespace tjy_forklift_bringup

#endif  // TJY_FORKLIFT_BRINGUP__SIMPLE_TASK_NODE_HPP_
