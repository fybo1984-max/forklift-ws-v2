#ifndef TJY_FORKLIFT_HARDWARE__PARKING_HOLD_REQUEST_INBOX_HPP_
#define TJY_FORKLIFT_HARDWARE__PARKING_HOLD_REQUEST_INBOX_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

#include "tjy_forklift_interfaces/msg/parking_hold_request.hpp"

namespace tjy_forklift_hardware
{

enum class ParkingHoldRequestResult
{
  kAcceptedNew,
  kAcceptedIdempotent,
  kRejectedMalformed,
  kRejectedReplayOrContradiction,
};

// This inbox is intentionally stop-only. It admits a monotonic request once
// and provides no release operation; normal motion can only be recovered via
// the owner's existing reviewed authority path after an attended restart.
class ParkingHoldRequestInbox final
{
public:
  static constexpr std::size_t kMaximumReasonBytes = 256U;

  ParkingHoldRequestResult observe(
    const tjy_forklift_interfaces::msg::ParkingHoldRequest & request) noexcept;

  std::optional<std::uint64_t> accepted_revision() const noexcept;

private:
  std::optional<std::uint64_t> accepted_revision_;
  std::string accepted_reason_;
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__PARKING_HOLD_REQUEST_INBOX_HPP_
