#include "tjy_forklift_hardware/parking_hold_request_inbox.hpp"

#include <utility>

namespace tjy_forklift_hardware
{

ParkingHoldRequestResult ParkingHoldRequestInbox::observe(
  const tjy_forklift_interfaces::msg::ParkingHoldRequest & request) noexcept
{
  try {
    if (!request.hold_requested || request.request_revision == 0U ||
      request.reason.empty() || request.reason.size() > kMaximumReasonBytes)
    {
      return ParkingHoldRequestResult::kRejectedMalformed;
    }

    if (accepted_revision_.has_value()) {
      if (request.request_revision < *accepted_revision_) {
        return ParkingHoldRequestResult::kRejectedReplayOrContradiction;
      }
      if (request.request_revision == *accepted_revision_) {
        return request.reason == accepted_reason_ ?
               ParkingHoldRequestResult::kAcceptedIdempotent :
               ParkingHoldRequestResult::kRejectedReplayOrContradiction;
      }
    }

    accepted_revision_ = request.request_revision;
    accepted_reason_ = request.reason;
    return ParkingHoldRequestResult::kAcceptedNew;
  } catch (...) {
    return ParkingHoldRequestResult::kRejectedMalformed;
  }
}

std::optional<std::uint64_t> ParkingHoldRequestInbox::accepted_revision() const noexcept
{
  return accepted_revision_;
}

}  // namespace tjy_forklift_hardware
