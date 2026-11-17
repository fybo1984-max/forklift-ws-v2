#include <atomic>
#include <csignal>
#include <filesystem>
#include <iostream>
#include <optional>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "tjy_forklift_bringup/keyboard_teleop_runner.hpp"
#include "tjy_forklift_bringup/production_preflight.hpp"
#include "tjy_forklift_hardware/can_owner_runtime_factory.hpp"

namespace
{

std::atomic_bool stop_requested{false};

void request_stop(int) noexcept
{
  stop_requested.store(true, std::memory_order_relaxed);
}

}  // namespace

int main(int argc, char ** argv)
{
  const bool preflight_only = argc == 3 && std::string(argv[1]) == "--preflight-only";
  if ((!preflight_only && argc != 2) || (preflight_only && argc != 3)) {
    std::cerr << "用法: forklift_keyboard_teleop [--preflight-only] 现场记录.yaml\n";
    return 2;
  }
  try {
    const auto envelope = std::filesystem::path(argv[preflight_only ? 2 : 1]);
    const auto config_share = ament_index_cpp::get_package_share_directory(
      "tjy_forklift_config");
    std::signal(SIGINT, request_stop);
    std::signal(SIGTERM, request_stop);
    return tjy_forklift_bringup::run_authorized_keyboard_teleop_start(
      config_share, std::optional<std::filesystem::path>(envelope),
      [preflight_only](const tjy_forklift_config::RuntimeConfiguration & runtime) {
        if (preflight_only) {
          return 0;
        }
        return tjy_forklift_bringup::run_keyboard_teleop(
          runtime, tjy_forklift_hardware::try_open_linux_can_owner_runtime,
          []() {return stop_requested.load(std::memory_order_relaxed);},
          std::cout, std::cerr);
      }, std::cerr);
  } catch (const std::exception & exception) {
    std::cerr << "键盘遥控入口拒绝启动: " << exception.what() << '\n';
    return 2;
  }
}
