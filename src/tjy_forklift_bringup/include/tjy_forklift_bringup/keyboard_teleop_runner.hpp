#ifndef TJY_FORKLIFT_BRINGUP__KEYBOARD_TELEOP_RUNNER_HPP_
#define TJY_FORKLIFT_BRINGUP__KEYBOARD_TELEOP_RUNNER_HPP_

#include <functional>
#include <ostream>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_hardware/can_owner_runtime_factory.hpp"

namespace tjy_forklift_bringup
{

// 人工低速挪车入口：唯一Owner、终端失联PARK、Ctrl-C/Q退出前持续PARK。
// 不启动ROS、Nav2、任务执行器或第二个CAN写入者。
int run_keyboard_teleop(
  const tjy_forklift_config::RuntimeConfiguration & runtime,
  const std::function<tjy_forklift_hardware::CanOwnerRuntimeOpenResult(
    const tjy_forklift_hardware::HardwareRuntimeConfig &)> & opener,
  const std::function<bool()> & stop_requested,
  std::ostream & output,
  std::ostream & error);

}  // namespace tjy_forklift_bringup

#endif  // TJY_FORKLIFT_BRINGUP__KEYBOARD_TELEOP_RUNNER_HPP_
