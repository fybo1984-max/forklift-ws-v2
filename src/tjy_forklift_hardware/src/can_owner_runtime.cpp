#include "tjy_forklift_hardware/can_owner_runtime.hpp"

#include <stdexcept>
#include <utility>

namespace tjy_forklift_hardware
{
namespace
{

bool valid_authority(ControlAuthority authority) noexcept
{
  switch (authority) {
    case ControlAuthority::kNone:
    case ControlAuthority::kNavigation:
    case ControlAuthority::kDocking:
    case ControlAuthority::kForkHeight:
      return true;
  }
  return false;
}

}  // namespace

CanOwnerRuntime::CanOwnerRuntime(
  std::unique_ptr<OwnedCanLinkMonitor> link_monitor,
  std::unique_ptr<CanOwnerEventLoop> event_loop,
  std::unique_ptr<AuthorityEpochPersistence> authority_epochs,
  CanOwnerOperatingMode operating_mode)
: link_monitor_(std::move(link_monitor)), event_loop_(std::move(event_loop)),
  authority_epochs_(std::move(authority_epochs)), operating_mode_(operating_mode)
{
  if (!link_monitor_ || !link_monitor_->valid()) {
    throw std::invalid_argument("CAN owner runtime requires a valid link monitor");
  }
  if (!event_loop_) {
    throw std::invalid_argument("CAN owner runtime requires an event loop");
  }
  if (!authority_epochs_ || !authority_epochs_->ready() ||
    authority_epochs_->high_watermark() == 0U)
  {
    throw std::invalid_argument(
            "CAN owner runtime requires restored authority epoch persistence");
  }
  authority_epoch_ = authority_epochs_->high_watermark();
  // Recovery establishes only a non-moving authority identity. This mutates
  // no transport and emits no parking or control frame; the normal event-loop
  // cycle remains the only write path after lifecycle activation.
  if (!event_loop_->set_authority(ControlAuthority::kNone, authority_epoch_)) {
    throw std::invalid_argument(
            "CAN owner runtime could not establish restored AUTHORITY_NONE");
  }
}

bool CanOwnerRuntime::set_authority(
  ControlAuthority authority, std::uint64_t epoch)
{
  const std::lock_guard<std::mutex> lock(cycle_mutex_);
  if (operating_mode_ == CanOwnerOperatingMode::kParkOnlyAcceptance &&
    authority != ControlAuthority::kNone)
  {
    static_cast<void>(event_loop_->set_authority(authority, epoch));
    static_cast<void>(event_loop_->request_shutdown_hold());
    return false;
  }
  if (authority_epoch_fault_latched_ || !valid_authority(authority)) {
    authority_epoch_fault_latched_ = true;
    static_cast<void>(event_loop_->request_shutdown_hold());
    return false;
  }
  if (authority == authority_ && epoch == authority_epoch_) {
    return true;
  }
  if (epoch <= authority_epochs_->high_watermark()) {
    authority_epoch_fault_latched_ = true;
    static_cast<void>(event_loop_->set_authority(authority, epoch));
    static_cast<void>(event_loop_->request_shutdown_hold());
    return false;
  }
  // Durability precedes in-memory authority. A crash after this write but
  // before the arbiter update only consumes an epoch; it cannot replay it.
  if (!authority_epochs_->advance_to(epoch)) {
    authority_epoch_fault_latched_ = true;
    static_cast<void>(event_loop_->request_shutdown_hold());
    return false;
  }
  if (!event_loop_->set_authority(authority, epoch)) {
    authority_epoch_fault_latched_ = true;
    static_cast<void>(event_loop_->request_shutdown_hold());
    return false;
  }
  authority_ = authority;
  authority_epoch_ = epoch;
  return true;
}

CanOwnerAuthorityState CanOwnerRuntime::authority_state()
{
  const std::lock_guard<std::mutex> lock(cycle_mutex_);
  return {authority_, authority_epoch_, authority_epoch_fault_latched_};
}

SubmitResult CanOwnerRuntime::submit(const IntentEnvelope & intent)
{
  if (operating_mode_ == CanOwnerOperatingMode::kParkOnlyAcceptance) {
    const auto result = event_loop_->submit(intent);
    static_cast<void>(event_loop_->request_shutdown_hold());
    return result;
  }
  return event_loop_->submit(intent);
}

void CanOwnerRuntime::update_external_gates(const OwnerExternalGates & gates)
{
  event_loop_->update_external_gates(gates);
}

void CanOwnerRuntime::update_fork_admission(
  const ForkHeightAdmission & admission)
{
  event_loop_->update_fork_admission(admission);
}

bool CanOwnerRuntime::request_shutdown_hold()
{
  return event_loop_->request_shutdown_hold();
}

CanOwnerRuntimeCycle CanOwnerRuntime::run_due_cycle()
{
  const std::lock_guard<std::mutex> lock(cycle_mutex_);
  CanOwnerRuntimeCycle result;
  result.link_monitor = link_monitor_->receive();
  switch (result.link_monitor.kind) {
    case CanLinkMonitorReceiveKind::kSnapshots:
      if (result.link_monitor.count == 0U ||
        result.link_monitor.count > result.link_monitor.snapshots.size() ||
        !event_loop_->observe_links(
          result.link_monitor.snapshots.data(), result.link_monitor.count))
      {
        monitor_fault_latched_ = true;
        static_cast<void>(event_loop_->report_link_monitor_fault());
      }
      break;
    case CanLinkMonitorReceiveKind::kIgnored:
    case CanLinkMonitorReceiveKind::kWouldBlock:
      break;
    case CanLinkMonitorReceiveKind::kKernelError:
    case CanLinkMonitorReceiveKind::kMalformed:
    case CanLinkMonitorReceiveKind::kIoFailure:
    default:
      monitor_fault_latched_ = true;
      static_cast<void>(event_loop_->report_link_monitor_fault());
      break;
  }

  result.owner = event_loop_->run_due_cycle();
  result.monitor_fault_latched = monitor_fault_latched_;
  result.authority_epoch_fault_latched = authority_epoch_fault_latched_;
  result.process_should_exit = false;
  return result;
}

}  // namespace tjy_forklift_hardware
