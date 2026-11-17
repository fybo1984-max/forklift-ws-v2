#include "tjy_forklift_hardware/can_owner_runtime_factory.hpp"

#include <exception>
#include <filesystem>
#include <string_view>
#include <utility>

#include "tjy_forklift_hardware/can_owner_event_loop.hpp"
#include "tjy_forklift_hardware/can_owner_send_session.hpp"
#include "tjy_forklift_hardware/authority_epoch_store.hpp"
#include "tjy_forklift_hardware/owner_lease.hpp"
#include "tjy_forklift_hardware/rtnetlink_can_monitor.hpp"

namespace tjy_forklift_hardware
{
namespace
{

void assign_detail(std::string & destination, std::string_view detail) noexcept
{
  try {
    destination.assign(detail.data(), detail.size());
  } catch (...) {
    destination.clear();
  }
}

CanOwnerRuntimeOpenResult failure(
  CanOwnerRuntimeOpenFailure reason, std::string_view detail) noexcept
{
  CanOwnerRuntimeOpenResult result;
  result.failure = reason;
  assign_detail(result.detail, detail);
  return result;
}

class LinuxCanOwnerRuntimeResourceProvider final :
  public CanOwnerRuntimeResourceProvider
{
public:
  std::unique_ptr<OwnedCanLinkMonitor> open_link_monitor(
    const DualCanTransportConfig & config, std::string * error) noexcept override
  {
    try {
      auto monitor = RtnetlinkCanMonitor::try_open(config, error);
      if (!monitor.has_value()) {
        return nullptr;
      }
      return std::make_unique<RtnetlinkCanMonitor>(std::move(*monitor));
    } catch (...) {
      if (error != nullptr) {
        try {
          *error = "link monitor allocation failed closed";
        } catch (...) {
        }
      }
      return nullptr;
    }
  }

  std::unique_ptr<OwnedCanTransport> open_transport(
    const DualCanTransportConfig & config, std::string * error) noexcept override
  {
    try {
      auto lease = DualCanOwnerLease::try_acquire(
        std::filesystem::path(config.owner_lock_directory),
        config.steering_interface, config.drive_lift_interface, error);
      if (!lease.has_value()) {
        return nullptr;
      }
      auto transport = DualSocketCanTransport::try_open(
        config, std::move(*lease), error);
      if (!transport.has_value()) {
        return nullptr;
      }
      return std::make_unique<DualSocketCanTransport>(std::move(*transport));
    } catch (...) {
      if (error != nullptr) {
        try {
          *error = "dual SocketCAN allocation failed closed";
        } catch (...) {
        }
      }
      return nullptr;
    }
  }
};

}  // namespace

CanOwnerRuntimeOpenResult try_assemble_can_owner_runtime(
  const HardwareRuntimeConfig & config,
  CanOwnerRuntimeResourceProvider & resources) noexcept
{
  try {
    std::string validation_error;
    if (!valid_socketcan_transport_config(config.transport, &validation_error)) {
      return failure(
        CanOwnerRuntimeOpenFailure::kInvalidConfiguration,
        validation_error);
    }
    const auto session_config = make_can_owner_send_session_config(config);
    const auto event_loop_config = make_can_owner_event_loop_config(config);

    // Missing/corrupt state rejects startup before NETLINK_ROUTE, the owner
    // lease, or PF_CAN. This first read is non-mutating; a second lock-held
    // read below closes the race with the preceding owner during handover.
    auto epoch_preflight = try_open_atomic_authority_epoch_store(
      config.authority_epoch_state_path);
    if (!epoch_preflight.ready()) {
      return failure(
        CanOwnerRuntimeOpenFailure::kAuthorityEpochRestoreFailed,
        epoch_preflight.detail.empty() ?
        "authority epoch high-water preflight failed closed" :
        epoch_preflight.detail);
    }
    const auto preflight_high_watermark =
      epoch_preflight.persistence->high_watermark();
    epoch_preflight.persistence.reset();

    std::string resource_error;
    auto monitor = resources.open_link_monitor(config.transport, &resource_error);
    if (!monitor || !monitor->valid()) {
      return failure(
        CanOwnerRuntimeOpenFailure::kLinkMonitorOpenFailed,
        resource_error.empty() ? "link monitor did not prove readiness" :
        resource_error);
    }

    resource_error.clear();
    auto transport = resources.open_transport(config.transport, &resource_error);
    if (!transport || !transport->owns_pair()) {
      return failure(
        CanOwnerRuntimeOpenFailure::kTransportOpenFailed,
        resource_error.empty() ? "dual CAN transport did not prove pair ownership" :
        resource_error);
    }

    // Re-read after the transport proves ownership of the fixed dual-CAN
    // lease. A predecessor may have advanced between preflight and handover;
    // decreasing or invalid state is a rollback and closes the new owner.
    auto authority_epochs = try_open_atomic_authority_epoch_store(
      config.authority_epoch_state_path);
    if (!authority_epochs.ready() ||
      authority_epochs.persistence->high_watermark() < preflight_high_watermark)
    {
      return failure(
        CanOwnerRuntimeOpenFailure::kAuthorityEpochRestoreFailed,
        authority_epochs.detail.empty() ?
        "authority epoch high-water restore failed closed" :
        authority_epochs.detail);
    }

    auto session = std::make_unique<CanOwnerSendSession>(
      session_config, std::move(transport),
      std::make_unique<SystemMonotonicClock>());
    auto event_loop = std::make_unique<CanOwnerEventLoop>(
      event_loop_config, std::move(session));

    CanOwnerRuntimeOpenResult result;
    result.runtime = std::make_unique<CanOwnerRuntime>(
      std::move(monitor), std::move(event_loop),
      std::move(authority_epochs.persistence), config.operating_mode);
    return result;
  } catch (const std::exception & exception) {
    return failure(
      CanOwnerRuntimeOpenFailure::kAssemblyFailed,
      exception.what());
  } catch (...) {
    return failure(
      CanOwnerRuntimeOpenFailure::kAssemblyFailed,
      "CAN owner runtime assembly failed closed: unknown error");
  }
}

CanOwnerRuntimeOpenResult try_open_linux_can_owner_runtime(
  const HardwareRuntimeConfig & config) noexcept
{
  LinuxCanOwnerRuntimeResourceProvider resources;
  return try_assemble_can_owner_runtime(config, resources);
}

}  // namespace tjy_forklift_hardware
