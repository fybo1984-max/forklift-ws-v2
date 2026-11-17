#ifndef TJY_FORKLIFT_BRINGUP__PRODUCTION_PREFLIGHT_HPP_
#define TJY_FORKLIFT_BRINGUP__PRODUCTION_PREFLIGHT_HPP_

#include <filesystem>
#include <functional>
#include <optional>
#include <ostream>
#include <string>
#include <vector>

#include "tjy_forklift_bringup/live_test_envelope_record.hpp"
#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_bringup
{

struct ProductionPreflightResult
{
  bool accepted{};
  std::vector<std::string> issues;
};

// 只检查当前最小生产图真实使用的模块；不存在旧八模块readiness旁路。
ProductionPreflightResult evaluate_minimal_navigation_preflight(
  const tjy_forklift_config::RuntimeConfiguration & runtime,
  const tjy_forklift_sensors::SensorConfiguration & sensors,
  const LiveTestEnvelopeRecord & envelope);

// 人工挪车与自动循环共用同一个双PCAN Owner，只绕开Nav2和任务执行器。
ProductionPreflightResult evaluate_keyboard_teleop_preflight(
  const tjy_forklift_config::RuntimeConfiguration & runtime,
  const LiveTestEnvelopeRecord & envelope);

using AuthorizedRuntimeStart = std::function<int(
    const tjy_forklift_config::RuntimeConfiguration &,
    const tjy_forklift_sensors::SensorConfiguration &)>;

int run_authorized_minimal_navigation_start(
  const std::filesystem::path & config_share,
  const std::optional<std::filesystem::path> & envelope_path,
  const AuthorizedRuntimeStart & authorized_start,
  std::ostream & error);

using AuthorizedManualStart = std::function<int(
    const tjy_forklift_config::RuntimeConfiguration &)>;

int run_authorized_keyboard_teleop_start(
  const std::filesystem::path & config_share,
  const std::optional<std::filesystem::path> & envelope_path,
  const AuthorizedManualStart & authorized_start,
  std::ostream & error);

}  // namespace tjy_forklift_bringup

#endif  // TJY_FORKLIFT_BRINGUP__PRODUCTION_PREFLIGHT_HPP_
