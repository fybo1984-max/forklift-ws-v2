#ifndef TJY_FORKLIFT_HARDWARE__CAN_OWNER_RUNTIME_FACTORY_HPP_
#define TJY_FORKLIFT_HARDWARE__CAN_OWNER_RUNTIME_FACTORY_HPP_

#include <memory>
#include <string>

#include "tjy_forklift_hardware/can_owner_runtime.hpp"
#include "tjy_forklift_hardware/hardware_runtime_config.hpp"
#include "tjy_forklift_hardware/socketcan_transport.hpp"

namespace tjy_forklift_hardware
{

enum class CanOwnerRuntimeOpenFailure
{
  kNone,
  kInvalidConfiguration,
  kAuthorityEpochRestoreFailed,
  kLinkMonitorOpenFailed,
  kTransportOpenFailed,
  kAssemblyFailed,
};

struct CanOwnerRuntimeOpenResult
{
  std::unique_ptr<CanOwnerRuntime> runtime;
  CanOwnerRuntimeOpenFailure failure{CanOwnerRuntimeOpenFailure::kNone};
  std::string detail;

  bool ready() const noexcept
  {
    return runtime != nullptr && failure == CanOwnerRuntimeOpenFailure::kNone;
  }
};

// Injectable only at the resource-open boundary. Production provides the
// fixed Linux implementation; tests provide inert objects so all-or-none
// lifetime behavior is verified without opening NETLINK_ROUTE or PF_CAN.
class CanOwnerRuntimeResourceProvider
{
public:
  virtual ~CanOwnerRuntimeResourceProvider() = default;
  virtual std::unique_ptr<OwnedCanLinkMonitor> open_link_monitor(
    const DualCanTransportConfig & config, std::string * error) noexcept = 0;
  virtual std::unique_ptr<OwnedCanTransport> open_transport(
    const DualCanTransportConfig & config, std::string * error) noexcept = 0;
};

CanOwnerRuntimeOpenResult try_assemble_can_owner_runtime(
  const HardwareRuntimeConfig & config,
  CanOwnerRuntimeResourceProvider & resources) noexcept;

// This is the sole production open path. It first opens the read-only link
// monitor, then acquires the YAML-owned host lock and opens both CAN sockets as
// one transport. No executable calls this function until the live gate is
// accepted.
CanOwnerRuntimeOpenResult try_open_linux_can_owner_runtime(
  const HardwareRuntimeConfig & config) noexcept;

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__CAN_OWNER_RUNTIME_FACTORY_HPP_
