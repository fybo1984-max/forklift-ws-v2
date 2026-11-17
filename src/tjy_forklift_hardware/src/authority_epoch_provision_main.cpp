#include <ament_index_cpp/get_package_share_directory.hpp>

#include <exception>
#include <filesystem>
#include <iostream>
#include <string>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_hardware/authority_epoch_store.hpp"
#include "tjy_forklift_hardware/hardware_runtime_config.hpp"
#include "tjy_forklift_hardware/owner_lease.hpp"

int main(int argc, char ** argv)
{
  if (argc != 2 || std::string(argv[1]) != "--initialize-once") {
    std::cerr <<
      "usage: forklift_authority_epoch_provision --initialize-once\n"
      "This command writes safety state and must be run only under the written "
      "attended provisioning envelope.\n";
    return 2;
  }

  try {
    const auto vehicle_path =
      ament_index_cpp::get_package_share_directory("tjy_forklift_config") +
      "/config/vehicle.yaml";
    const auto vehicle =
      tjy_forklift_config::parse_vehicle_configuration_file(vehicle_path);
    if (vehicle.can.owner_runtime.enabled) {
      std::cerr <<
        "authority epoch provisioning rejected: CAN owner runtime must remain disabled\n";
      return 3;
    }
    const auto hardware =
      tjy_forklift_hardware::make_hardware_runtime_config(vehicle);

    std::string lease_error;
    auto lease = tjy_forklift_hardware::DualCanOwnerLease::try_acquire(
      std::filesystem::path(hardware.transport.owner_lock_directory),
      hardware.transport.steering_interface,
      hardware.transport.drive_lift_interface,
      &lease_error);
    if (!lease.has_value() || !lease->owns_pair()) {
      std::cerr << "authority epoch provisioning rejected: " <<
        (lease_error.empty() ? "sole dual-CAN owner lease unavailable" : lease_error) <<
        '\n';
      return 4;
    }

    auto initialized =
      tjy_forklift_hardware::try_initialize_atomic_authority_epoch_store(
      hardware.authority_epoch_state_path);
    if (!initialized.ready()) {
      std::cerr << "authority epoch provisioning rejected: " <<
        initialized.detail << '\n';
      return 5;
    }
    std::cout << "initialized authority epoch state at " <<
      hardware.authority_epoch_state_path << " with high-water mark " <<
      initialized.persistence->high_watermark() << '\n';
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "authority epoch provisioning rejected: " << error.what() << '\n';
    return 6;
  }
}
