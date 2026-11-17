#ifndef TJY_FORKLIFT_HARDWARE__FEEDBACK_ROUTER_HPP_
#define TJY_FORKLIFT_HARDWARE__FEEDBACK_ROUTER_HPP_

#include <cstdint>
#include <optional>

#include "tjy_forklift_hardware/can_owner_core.hpp"
#include "tjy_forklift_hardware/protocol.hpp"

namespace tjy_forklift_hardware
{

enum class FeedbackRouteStatus
{
  kAccepted,
  kIgnored,
  kRejectedWrongBus,
  kRejectedMalformed,
};

struct FeedbackSnapshot
{
  std::optional<TractionFeedback> traction;
  std::optional<SteeringFeedback> steering;
  std::optional<ForkHeightFeedback> fork_height;
  std::optional<ControllerFaultFeedback> controller_fault;
  std::optional<BatteryFeedback> battery;
  std::uint64_t revision{};
};

// Decodes received frames and updates freshness only for the verified physical
// bus role. It cannot send frames and has no socket or ROS dependency.
class FeedbackRouter final
{
public:
  explicit FeedbackRouter(ProtocolCalibration calibration);

  FeedbackRouteStatus observe(
    CanBusRole bus, const CanFrame & frame,
    MonotonicTime received_at, CanOwnerCore & owner) noexcept;

  const FeedbackSnapshot & snapshot() const noexcept;

private:
  static std::optional<CanBusRole> expected_bus(std::uint16_t id) noexcept;
  static bool valid_bus(CanBusRole bus) noexcept;
  void increment_revision() noexcept;

  ProtocolCalibration calibration_;
  FeedbackSnapshot snapshot_;
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__FEEDBACK_ROUTER_HPP_
