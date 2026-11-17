#ifndef TJY_FORKLIFT_HARDWARE__CAN_INTERFACE_SETUP_HPP_
#define TJY_FORKLIFT_HARDWARE__CAN_INTERFACE_SETUP_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "tjy_forklift_config/runtime_config.hpp"

namespace tjy_forklift_hardware
{

enum class CanInterfaceMode : std::uint8_t
{
  kPassiveListenOnly,
  kOwnerWritable,
};

struct CanInterfaceRoleSetup
{
  std::string interface;
  std::uint32_t bitrate{};
  std::uint32_t device_port{};
  double sample_point{};
  std::uint32_t sjw{};
};

struct DualCanInterfaceSetup
{
  std::string driver;
  std::string usb_path;
  std::uint32_t tx_queue_length{};
  std::uint32_t restart_ms{};
  bool bus_error_reporting{};
  CanInterfaceRoleSetup steering;
  CanInterfaceRoleSetup drive_lift;
};

struct ObservedCanInterface
{
  std::string interface;
  std::string driver;
  std::string usb_path;
  std::uint32_t device_port{};
};

using ProcessArguments = std::vector<std::string>;

DualCanInterfaceSetup make_can_interface_setup(
  const tjy_forklift_config::VehicleConfiguration & vehicle);

bool validate_can_interface_identity(
  const DualCanInterfaceSetup & expected,
  const ObservedCanInterface & steering,
  const ObservedCanInterface & drive_lift,
  std::string * error);

// 只生成无shell的ip参数；调用方必须持有双总线owner锁，并在失败时把两路都保持为down。
std::vector<ProcessArguments> make_can_interface_commands(
  const DualCanInterfaceSetup & setup, CanInterfaceMode mode);

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__CAN_INTERFACE_SETUP_HPP_
