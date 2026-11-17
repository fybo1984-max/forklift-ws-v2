#include "tjy_forklift_hardware/can_interface_setup.hpp"

#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace tjy_forklift_hardware
{
namespace
{

void assign_error(std::string * error, const std::string & message)
{
  if (error != nullptr) {
    *error = message;
  }
}

std::string decimal(double value)
{
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(3) << value;
  return stream.str();
}

ProcessArguments link_state(const std::string & interface, const std::string & state)
{
  return {"/sbin/ip", "link", "set", "dev", interface, state};
}

ProcessArguments configure_bus(
  const CanInterfaceRoleSetup & role, const DualCanInterfaceSetup & setup,
  CanInterfaceMode mode)
{
  return {
    "/sbin/ip", "link", "set", "dev", role.interface, "type", "can",
    "bitrate", std::to_string(role.bitrate),
    "sample-point", decimal(role.sample_point),
    "sjw", std::to_string(role.sjw),
    "restart-ms", std::to_string(setup.restart_ms),
    "berr-reporting", setup.bus_error_reporting ? "on" : "off",
    "listen-only", mode == CanInterfaceMode::kPassiveListenOnly ? "on" : "off"};
}

ProcessArguments configure_queue(
  const CanInterfaceRoleSetup & role, const DualCanInterfaceSetup & setup)
{
  return {
    "/sbin/ip", "link", "set", "dev", role.interface,
    "txqueuelen", std::to_string(setup.tx_queue_length)};
}

bool identity_matches(
  const DualCanInterfaceSetup & expected, const CanInterfaceRoleSetup & role,
  const ObservedCanInterface & observed, std::string * error)
{
  if (observed.interface != role.interface) {
    assign_error(error, "接口名称不匹配: expected=" + role.interface +
      ", observed=" + observed.interface);
    return false;
  }
  if (observed.driver != expected.driver || observed.usb_path != expected.usb_path ||
    observed.device_port != role.device_port)
  {
    assign_error(error, "PCAN物理身份不匹配: " + role.interface);
    return false;
  }
  return true;
}

}  // namespace

DualCanInterfaceSetup make_can_interface_setup(
  const tjy_forklift_config::VehicleConfiguration & vehicle)
{
  const auto & can = vehicle.can;
  if (can.topology != "dual_direct" || can.driver_module != "pcan" ||
    can.driver_api != "socketcan_netdev")
  {
    throw std::invalid_argument("接口配置只接受已审核的双PCAN SocketCAN拓扑");
  }
  return {
    can.driver_module,
    can.interface_setup.usb_path,
    can.interface_setup.tx_queue_length,
    can.interface_setup.restart_ms,
    can.interface_setup.bus_error_reporting,
    {can.steering.interface, can.steering.bitrate,
      can.interface_setup.steering.device_port,
      can.interface_setup.steering.sample_point,
      can.interface_setup.steering.sjw},
    {can.drive_lift.interface, can.drive_lift.bitrate,
      can.interface_setup.drive_lift.device_port,
      can.interface_setup.drive_lift.sample_point,
      can.interface_setup.drive_lift.sjw}};
}

bool validate_can_interface_identity(
  const DualCanInterfaceSetup & expected,
  const ObservedCanInterface & steering,
  const ObservedCanInterface & drive_lift,
  std::string * error)
{
  if (expected.steering.interface == expected.drive_lift.interface ||
    expected.steering.device_port == expected.drive_lift.device_port)
  {
    assign_error(error, "双PCAN接口或物理通道重复");
    return false;
  }
  if (!identity_matches(expected, expected.steering, steering, error)) {
    return false;
  }
  return identity_matches(expected, expected.drive_lift, drive_lift, error);
}

std::vector<ProcessArguments> make_can_interface_commands(
  const DualCanInterfaceSetup & setup, CanInterfaceMode mode)
{
  if (setup.steering.interface.empty() || setup.drive_lift.interface.empty() ||
    setup.steering.interface == setup.drive_lift.interface ||
    setup.steering.bitrate == 0U || setup.drive_lift.bitrate == 0U ||
    setup.tx_queue_length == 0U)
  {
    throw std::invalid_argument("双PCAN接口配置不完整");
  }

  return {
    link_state(setup.steering.interface, "down"),
    link_state(setup.drive_lift.interface, "down"),
    configure_bus(setup.steering, setup, mode),
    configure_queue(setup.steering, setup),
    configure_bus(setup.drive_lift, setup, mode),
    configure_queue(setup.drive_lift, setup),
    link_state(setup.steering.interface, "up"),
    link_state(setup.drive_lift.interface, "up")};
}

}  // namespace tjy_forklift_hardware
