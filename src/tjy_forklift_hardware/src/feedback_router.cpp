#include "tjy_forklift_hardware/feedback_router.hpp"

#include <limits>
#include <type_traits>
#include <variant>

namespace tjy_forklift_hardware
{

FeedbackRouter::FeedbackRouter(ProtocolCalibration calibration)
: calibration_(calibration)
{
  // Reuse protocol validation without inventing a second calibration schema.
  static_cast<void>(traction_rpm_to_speed_mps(0, calibration_));
}

FeedbackRouteStatus FeedbackRouter::observe(
  CanBusRole bus, const CanFrame & frame,
  MonotonicTime received_at, CanOwnerCore & owner) noexcept
{
  if (!valid_bus(bus)) {
    static_cast<void>(owner.report_protocol_fault());
    return FeedbackRouteStatus::kRejectedWrongBus;
  }

  const auto routed_bus = expected_bus(frame.id);
  if (!routed_bus.has_value()) {
    return FeedbackRouteStatus::kIgnored;
  }
  if (*routed_bus != bus) {
    static_cast<void>(owner.report_protocol_fault());
    return FeedbackRouteStatus::kRejectedWrongBus;
  }

  try {
    const auto decoded = decode_feedback(frame, calibration_);
    if (!decoded.has_value()) {
      return FeedbackRouteStatus::kIgnored;
    }

    bool accepted = true;
    std::visit(
      [this, received_at, &owner, &accepted](const auto & value) {
        using Value = std::decay_t<decltype(value)>;
        if constexpr (std::is_same_v<Value, TractionFeedback>) {
          snapshot_.traction = value;
          accepted = owner.observe_feedback(FeedbackChannel::kTraction, received_at);
        } else if constexpr (std::is_same_v<Value, SteeringFeedback>) {
          snapshot_.steering = value;
          accepted = owner.observe_steering_feedback(value.encoder_raw, received_at);
        } else if constexpr (std::is_same_v<Value, ForkHeightFeedback>) {
          if (!value.service_data_header_valid) {
            accepted = owner.report_protocol_fault();
          } else {
            snapshot_.fork_height = value;
            accepted = owner.observe_feedback(FeedbackChannel::kForkHeight, received_at);
          }
        } else if constexpr (std::is_same_v<Value, ControllerFaultFeedback>) {
          snapshot_.controller_fault = value;
          accepted = owner.observe_controller_fault(value.code, received_at);
        } else if constexpr (std::is_same_v<Value, BatteryFeedback>) {
          snapshot_.battery = value;
        } else if constexpr (std::is_same_v<Value, SteeringHeartbeat>) {
          // 0x080 is an observed heartbeat, not one of the four feedback leases.
        }
      }, *decoded);
    if (!accepted) {
      return FeedbackRouteStatus::kRejectedMalformed;
    }
    increment_revision();
    return FeedbackRouteStatus::kAccepted;
  } catch (...) {
    static_cast<void>(owner.report_protocol_fault());
    return FeedbackRouteStatus::kRejectedMalformed;
  }
}

const FeedbackSnapshot & FeedbackRouter::snapshot() const noexcept
{
  return snapshot_;
}

std::optional<CanBusRole> FeedbackRouter::expected_bus(std::uint16_t id) noexcept
{
  switch (id) {
    case kSteeringFeedbackId:
    case kForkHeightPdoId:
    case kHeightResponseId:
      return CanBusRole::kSteering;
    case kTractionFeedbackId:
    case kFaultFeedbackId:
    case kBatteryFeedbackId:
      return CanBusRole::kDriveLift;
    case kControlPrefixId:
      // The protocol uses 0x080 in both outbound streams. It therefore cannot
      // prove a received frame's physical role or refresh a feedback lease.
      return std::nullopt;
    default:
      return std::nullopt;
  }
}

bool FeedbackRouter::valid_bus(CanBusRole bus) noexcept
{
  return bus == CanBusRole::kSteering || bus == CanBusRole::kDriveLift;
}

void FeedbackRouter::increment_revision() noexcept
{
  if (snapshot_.revision != std::numeric_limits<std::uint64_t>::max()) {
    ++snapshot_.revision;
  }
}

}  // namespace tjy_forklift_hardware
