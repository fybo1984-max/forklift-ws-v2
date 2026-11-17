#ifndef TJY_FORKLIFT_HARDWARE__CAN_OWNER_SET_FORK_HEIGHT_BACKEND_HPP_
#define TJY_FORKLIFT_HARDWARE__CAN_OWNER_SET_FORK_HEIGHT_BACKEND_HPP_

#include <memory>
#include <mutex>
#include <optional>

#include "tjy_forklift_hardware/can_owner_lifecycle_node.hpp"
#include "tjy_forklift_hardware/set_fork_height_action_runtime.hpp"

namespace tjy_forklift_hardware
{

// The only production SetForkHeight backend. It submits typed intent to the
// already-existing dual-CAN owner and returns that owner's single decoded
// cycle; it owns no socket, writer, encoder or thread.
class CanOwnerSetForkHeightBackend final : public SetForkHeightOwnerBackend
{
public:
  explicit CanOwnerSetForkHeightBackend(
    std::shared_ptr<CanOwnerLifecycleNode> owner);

  bool submit_heartbeat(const SetForkHeightIntentHeartbeat & heartbeat) override;
  void request_hold(OwnerDockingActionIdentity identity) noexcept override;
  bool release_action(OwnerDockingActionIdentity identity) noexcept override;
  std::optional<SetForkHeightOwnerObservation> take_observation() noexcept override;

private:
  const std::shared_ptr<CanOwnerLifecycleNode> owner_;
  std::mutex mutex_;
  std::optional<OwnerDockingTransferBinding> pending_binding_;
  std::optional<OwnerDockingActionIdentity> bound_identity_;
  std::optional<OwnerDockingActionIdentity> held_identity_;
  std::uint64_t last_cycle_feedback_revision_{};
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__CAN_OWNER_SET_FORK_HEIGHT_BACKEND_HPP_
