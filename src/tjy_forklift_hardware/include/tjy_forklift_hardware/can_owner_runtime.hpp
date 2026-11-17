#ifndef TJY_FORKLIFT_HARDWARE__CAN_OWNER_RUNTIME_HPP_
#define TJY_FORKLIFT_HARDWARE__CAN_OWNER_RUNTIME_HPP_

#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>

#include "tjy_forklift_hardware/authority_epoch_store.hpp"
#include "tjy_forklift_hardware/can_owner_event_loop.hpp"
#include "tjy_forklift_hardware/rtnetlink_can_monitor.hpp"

namespace tjy_forklift_hardware
{

struct CanOwnerRuntimeCycle
{
  CanLinkMonitorReceiveResult link_monitor;
  CanOwnerEventLoopCycle owner;
  bool monitor_fault_latched{false};
  bool authority_epoch_fault_latched{false};
  bool process_should_exit{false};
};

struct CanOwnerAuthorityState
{
  ControlAuthority authority{ControlAuthority::kNone};
  std::uint64_t epoch{};
  bool persistence_fault_latched{false};
};

// Owns the read-only link source and the serialized owner loop as one runtime
// unit. It does not create either dependency, open a socket or own a thread;
// production and offline factories decide which implementations are injected.
class CanOwnerRuntime final
{
public:
  CanOwnerRuntime(
    std::unique_ptr<OwnedCanLinkMonitor> link_monitor,
    std::unique_ptr<CanOwnerEventLoop> event_loop,
    std::unique_ptr<AuthorityEpochPersistence> authority_epochs,
    CanOwnerOperatingMode operating_mode = CanOwnerOperatingMode::kProduction);
  ~CanOwnerRuntime() = default;

  CanOwnerRuntime(const CanOwnerRuntime &) = delete;
  CanOwnerRuntime & operator=(const CanOwnerRuntime &) = delete;
  CanOwnerRuntime(CanOwnerRuntime &&) = delete;
  CanOwnerRuntime & operator=(CanOwnerRuntime &&) = delete;

  bool set_authority(ControlAuthority authority, std::uint64_t epoch);
  CanOwnerAuthorityState authority_state();
  SubmitResult submit(const IntentEnvelope & intent);
  void update_external_gates(const OwnerExternalGates & gates);
  void update_fork_admission(const ForkHeightAdmission & admission);
  bool request_shutdown_hold();

  // Exactly one nonblocking netlink receive precedes one due owner cycle. A
  // single datagram may contain ordered transitions for both physical links;
  // they are committed under the event loop's one serialization lock.
  CanOwnerRuntimeCycle run_due_cycle();

private:
  const std::unique_ptr<OwnedCanLinkMonitor> link_monitor_;
  const std::unique_ptr<CanOwnerEventLoop> event_loop_;
  const std::unique_ptr<AuthorityEpochPersistence> authority_epochs_;
  std::mutex cycle_mutex_;
  bool monitor_fault_latched_{false};
  ControlAuthority authority_{ControlAuthority::kNone};
  std::uint64_t authority_epoch_{};
  bool authority_epoch_fault_latched_{false};
  CanOwnerOperatingMode operating_mode_{CanOwnerOperatingMode::kProduction};
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__CAN_OWNER_RUNTIME_HPP_
