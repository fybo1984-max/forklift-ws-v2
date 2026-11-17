#include "tjy_forklift_hardware/can_interface_setup.hpp"

#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_hardware/owner_lease.hpp"

namespace hw = tjy_forklift_hardware;

namespace
{

std::string trim(std::string value)
{
  const auto first = value.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return {};
  }
  const auto last = value.find_last_not_of(" \t\r\n");
  return value.substr(first, last - first + 1U);
}

std::string read_text(const std::filesystem::path & path)
{
  std::ifstream stream(path);
  if (!stream) {
    throw std::runtime_error("无法读取 " + path.string());
  }
  std::ostringstream output;
  output << stream.rdbuf();
  return trim(output.str());
}

std::string driver_name(const std::string & interface)
{
  std::error_code error;
  const auto path = std::filesystem::canonical(
    std::filesystem::path("/sys/class/net") / interface / "device/driver", error);
  if (error || path.empty()) {
    throw std::runtime_error("无法核对接口驱动: " + interface);
  }
  return path.filename().string();
}

std::uint32_t device_port(const std::string & interface)
{
  const auto value = read_text(
    std::filesystem::path("/sys/class/net") / interface / "dev_port");
  std::size_t consumed = 0U;
  const auto parsed = std::stoul(value, &consumed, 0);
  if (consumed != value.size() || parsed > std::numeric_limits<std::uint32_t>::max()) {
    throw std::runtime_error("无效dev_port: " + interface);
  }
  return static_cast<std::uint32_t>(parsed);
}

std::vector<char *> argv_for(const hw::ProcessArguments & arguments)
{
  std::vector<char *> result;
  result.reserve(arguments.size() + 1U);
  for (const auto & argument : arguments) {
    result.push_back(const_cast<char *>(argument.c_str()));
  }
  result.push_back(nullptr);
  return result;
}

int wait_child(pid_t child)
{
  int status = 0;
  while (::waitpid(child, &status, 0) < 0) {
    if (errno != EINTR) {
      return -1;
    }
  }
  return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

bool run_process(const hw::ProcessArguments & arguments)
{
  auto child_arguments = argv_for(arguments);
  const pid_t child = ::fork();
  if (child < 0) {
    return false;
  }
  if (child == 0) {
    ::execv(child_arguments[0], child_arguments.data());
    _exit(127);
  }
  return wait_child(child) == 0;
}

std::string capture_process(const hw::ProcessArguments & arguments)
{
  int descriptors[2]{};
  if (::pipe(descriptors) != 0) {
    throw std::runtime_error("无法创建身份核验管道");
  }
  auto child_arguments = argv_for(arguments);
  const pid_t child = ::fork();
  if (child < 0) {
    ::close(descriptors[0]);
    ::close(descriptors[1]);
    throw std::runtime_error("无法启动身份核验进程");
  }
  if (child == 0) {
    ::close(descriptors[0]);
    if (::dup2(descriptors[1], STDOUT_FILENO) < 0) {
      _exit(127);
    }
    ::close(descriptors[1]);
    ::execv(child_arguments[0], child_arguments.data());
    _exit(127);
  }

  ::close(descriptors[1]);
  std::string output;
  std::array<char, 4096> buffer{};
  for (;;) {
    const auto count = ::read(descriptors[0], buffer.data(), buffer.size());
    if (count < 0 && errno == EINTR) {
      continue;
    }
    if (count <= 0) {
      break;
    }
    if (output.size() + static_cast<std::size_t>(count) > 65536U) {
      ::close(descriptors[0]);
      static_cast<void>(wait_child(child));
      throw std::runtime_error("身份核验输出超出限制");
    }
    output.append(buffer.data(), static_cast<std::size_t>(count));
  }
  ::close(descriptors[0]);
  if (wait_child(child) != 0) {
    throw std::runtime_error("udevadm身份核验失败");
  }
  return output;
}

std::string property(const std::string & text, const std::string & key)
{
  std::istringstream lines(text);
  std::string line;
  const std::string prefix = key + "=";
  while (std::getline(lines, line)) {
    if (line.rfind(prefix, 0U) == 0U) {
      return line.substr(prefix.size());
    }
  }
  throw std::runtime_error("udev缺少属性: " + key);
}

hw::ObservedCanInterface observe(const std::string & interface)
{
  const auto udev = capture_process({
      "/usr/bin/udevadm", "info", "--query=property",
      "--path=/sys/class/net/" + interface});
  return {interface, driver_name(interface), property(udev, "ID_PATH"), device_port(interface)};
}

void keep_both_down(const hw::DualCanInterfaceSetup & setup)
{
  static_cast<void>(run_process(
      {"/sbin/ip", "link", "set", "dev", setup.steering.interface, "down"}));
  static_cast<void>(run_process(
      {"/sbin/ip", "link", "set", "dev", setup.drive_lift.interface, "down"}));
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 3) {
    std::cerr << "用法: forklift_can_interface_config VEHICLE_YAML "
              << "--check|--auto|--passive|--owner|--park-only-owner|"
              << "--motion-acceptance-owner\n";
    return 2;
  }

  try {
    const auto vehicle = tjy_forklift_config::parse_vehicle_configuration_file(argv[1]);
    const auto setup = hw::make_can_interface_setup(vehicle);
    const std::string mode_argument = argv[2];
    if (mode_argument != "--check" && mode_argument != "--auto" &&
      mode_argument != "--passive" && mode_argument != "--owner" &&
      mode_argument != "--park-only-owner" &&
      mode_argument != "--motion-acceptance-owner")
    {
      throw std::invalid_argument("未知模式");
    }

    const auto steering = observe(setup.steering.interface);
    const auto drive_lift = observe(setup.drive_lift.interface);
    std::string identity_error;
    if (!hw::validate_can_interface_identity(
        setup, steering, drive_lift, &identity_error))
    {
      throw std::runtime_error(identity_error);
    }

    if (mode_argument == "--check") {
      std::cout << "PASS: 双PCAN物理身份匹配，未改动接口\n";
      return 0;
    }
    const bool automatic_owner = mode_argument == "--auto" &&
      vehicle.can.owner_runtime.enabled &&
      vehicle.can.owner_runtime.field_acceptance_accepted;
    if (mode_argument == "--owner" &&
      (!vehicle.can.owner_runtime.enabled ||
      !vehicle.can.owner_runtime.field_acceptance_accepted))
    {
      throw std::runtime_error("owner运行开关或现场门禁未通过，拒绝可写模式");
    }
    const bool park_only_owner = mode_argument == "--park-only-owner";
    if (park_only_owner &&
      (!vehicle.can.owner_runtime.park_only_acceptance_enabled ||
      vehicle.can.owner_runtime.enabled))
    {
      throw std::runtime_error(
              "PARK-only验收开关未开启或生产owner仍开启，拒绝验收可写模式");
    }
    const bool motion_acceptance_owner =
      mode_argument == "--motion-acceptance-owner";
    if (motion_acceptance_owner &&
      (!vehicle.can.owner_runtime.motion_acceptance_enabled ||
      vehicle.can.owner_runtime.enabled ||
      vehicle.can.owner_runtime.park_only_acceptance_enabled))
    {
      throw std::runtime_error(
              "受限动作验收开关未独占开启，拒绝验收可写模式");
    }
    // 显式passive只会撤销发送能力。即使生产开关仍为true，也必须允许退出路径
    // 无条件把两路接口恢复为只听，避免异常结束后遗留可写链路。
    if (::geteuid() != 0) {
      throw std::runtime_error("接口配置必须由root执行");
    }

    std::string lease_error;
    auto lease = hw::DualCanOwnerLease::try_acquire(
      vehicle.can.owner_lock_directory, setup.steering.interface,
      setup.drive_lift.interface, &lease_error);
    if (!lease.has_value()) {
      throw std::runtime_error("无法取得双PCAN互斥锁: " + lease_error);
    }

    const auto mode = mode_argument == "--owner" || automatic_owner ||
      park_only_owner || motion_acceptance_owner ?
      hw::CanInterfaceMode::kOwnerWritable : hw::CanInterfaceMode::kPassiveListenOnly;
    for (const auto & command : hw::make_can_interface_commands(setup, mode)) {
      if (!run_process(command)) {
        // 配置中途失败时两路都保持down，避免半套角色继续运行或发送旧队列。
        keep_both_down(setup);
        throw std::runtime_error("双PCAN配置失败；两路已尝试保持down");
      }
    }
    std::cout << "PASS: 双PCAN已配置为 "
              << (mode == hw::CanInterfaceMode::kPassiveListenOnly ?
                "listen-only" : "owner-writable") << "\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
