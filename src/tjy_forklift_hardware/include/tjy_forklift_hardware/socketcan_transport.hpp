#ifndef TJY_FORKLIFT_HARDWARE__SOCKETCAN_TRANSPORT_HPP_
#define TJY_FORKLIFT_HARDWARE__SOCKETCAN_TRANSPORT_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

#include "tjy_forklift_hardware/hardware_runtime_config.hpp"
#include "tjy_forklift_hardware/owner_lease.hpp"
#include "tjy_forklift_hardware/parking_scheduler.hpp"
#include "tjy_forklift_hardware/protocol.hpp"

namespace tjy_forklift_hardware
{

// Architecture-neutral image of Linux struct can_frame. Keeping conversion
// pure allows offline verification without opening a PF_CAN socket.
struct SocketCanFrameImage
{
  std::uint32_t can_id{};
  std::uint8_t can_dlc{};
  std::array<std::uint8_t, 8> data{};
};

struct ReceiveFilterContract
{
  std::array<std::uint16_t, 4> identifiers{};
  std::size_t count{};
};

enum class TransportReceiveKind
{
  kData,
  kError,
  kWouldBlock,
  kUnsupportedFrame,
  kIoFailure,
};

struct TransportReceiveResult
{
  TransportReceiveKind kind{TransportReceiveKind::kWouldBlock};
  CanBusRole bus{CanBusRole::kSteering};
  std::optional<CanFrame> frame;
  // Linux CAN error-class bits are diagnostic input for the owner health
  // adapter. In particular CAN_ERR_BUSOFF must enter persistent safe hold.
  std::uint32_t error_class_mask{};
  int system_error{};
  // Classified inside the Linux transport so the architecture-neutral owner
  // session does not duplicate kernel ABI constants.
  bool bus_off{false};
};

struct TransportSendResult
{
  bool success{false};
  int system_error{};
};

// A send session owns exactly one implementation of this interface for its
// entire lifetime. Production uses DualSocketCanTransport; offline tests use a
// deterministic fake without opening PF_CAN.
class OwnedCanTransport
{
public:
  virtual ~OwnedCanTransport() = default;
  virtual bool owns_pair() const noexcept = 0;
  virtual TransportSendResult send(
    CanBusRole bus, const CanFrame & frame) noexcept = 0;
  virtual TransportReceiveResult receive(CanBusRole bus) noexcept = 0;
};

bool valid_socketcan_transport_config(
  const DualCanTransportConfig & config, std::string * error = nullptr) noexcept;
std::optional<ReceiveFilterContract> receive_filter_contract(CanBusRole bus) noexcept;
SocketCanFrameImage encode_socketcan_frame(const CanFrame & frame);
std::optional<CanFrame> decode_socketcan_frame_image(
  const SocketCanFrameImage & frame) noexcept;

// The transport owns both sockets and the move-only host lease as one unit.
// There is deliberately no single-interface constructor: partial ownership
// must never become a vehicle writer. This class is not thread-safe; the sole
// owner process serializes receive, policy and send operations.
class DualSocketCanTransport final : public OwnedCanTransport
{
public:
  static std::optional<DualSocketCanTransport> try_open(
    const DualCanTransportConfig & config,
    DualCanOwnerLease lease,
    std::string * error = nullptr) noexcept;

  ~DualSocketCanTransport() override;
  DualSocketCanTransport(DualSocketCanTransport && other) noexcept;
  DualSocketCanTransport & operator=(DualSocketCanTransport && other) noexcept;
  DualSocketCanTransport(const DualSocketCanTransport &) = delete;
  DualSocketCanTransport & operator=(const DualSocketCanTransport &) = delete;

  bool owns_pair() const noexcept override;
  TransportSendResult send(
    CanBusRole bus, const CanFrame & frame) noexcept override;
  TransportReceiveResult receive(CanBusRole bus) noexcept override;

private:
  DualSocketCanTransport(
    int steering_descriptor, int drive_lift_descriptor,
    DualCanOwnerLease lease) noexcept;
  void close() noexcept;
  int descriptor(CanBusRole bus) const noexcept;

  int steering_descriptor_{-1};
  int drive_lift_descriptor_{-1};
  std::optional<DualCanOwnerLease> lease_;
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__SOCKETCAN_TRANSPORT_HPP_
