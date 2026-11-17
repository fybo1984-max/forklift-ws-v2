#include "tjy_forklift_hardware/socketcan_transport.hpp"

#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <cstring>
#include <exception>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_hardware
{
namespace
{

void assign_error(std::string * output, const std::string & message) noexcept
{
  if (output == nullptr) {
    return;
  }
  try {
    *output = message;
  } catch (...) {
    // Diagnostics allocation must never convert a denied open into success.
  }
}

int open_bound_socket(
  const std::string & interface_name, CanBusRole role, std::string & error)
{
  const unsigned int interface_index = ::if_nametoindex(interface_name.c_str());
  if (interface_index == 0U) {
    error = "SocketCAN interface " + interface_name + " was not found";
    return -1;
  }

  const int descriptor = ::socket(
    PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
  if (descriptor < 0) {
    error = "PF_CAN socket open failed for " + interface_name + ": " +
      std::strerror(errno);
    return -1;
  }

  const can_err_mask_t error_mask = CAN_ERR_MASK;
  if (::setsockopt(
      descriptor, SOL_CAN_RAW, CAN_RAW_ERR_FILTER,
      &error_mask, sizeof(error_mask)) != 0)
  {
    error = "CAN error filter failed for " + interface_name + ": " +
      std::strerror(errno);
    static_cast<void>(::close(descriptor));
    return -1;
  }

  // These receive filters encode the admitted dual-PCAN role boundary. They
  // do not alter bitrate or device state and never admit command echoes.
  const auto contract = receive_filter_contract(role);
  if (!contract.has_value()) {
    error = "invalid CAN role for " + interface_name;
    static_cast<void>(::close(descriptor));
    return -1;
  }
  std::array<can_filter, 4> filters{};
  for (std::size_t index = 0U; index < contract->count; ++index) {
    filters[index] = {contract->identifiers[index], CAN_SFF_MASK};
  }
  const auto filter_size = static_cast<socklen_t>(
    contract->count * sizeof(can_filter));
  if (::setsockopt(
      descriptor, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(), filter_size) != 0)
  {
    error = "CAN receive filter failed for " + interface_name + ": " +
      std::strerror(errno);
    static_cast<void>(::close(descriptor));
    return -1;
  }

  sockaddr_can address{};
  address.can_family = AF_CAN;
  address.can_ifindex = static_cast<int>(interface_index);
  if (::bind(
      descriptor, reinterpret_cast<const sockaddr *>(&address),
      sizeof(address)) != 0)
  {
    error = "CAN bind failed for " + interface_name + ": " +
      std::strerror(errno);
    static_cast<void>(::close(descriptor));
    return -1;
  }
  return descriptor;
}

void close_descriptor(int & descriptor) noexcept
{
  if (descriptor >= 0) {
    static_cast<void>(::close(descriptor));
    descriptor = -1;
  }
}

}  // namespace

bool valid_socketcan_transport_config(
  const DualCanTransportConfig & config, std::string * error) noexcept
{
  try {
    assign_error(error, "");
    if (config.driver_api != "socketcan_netdev") {
      assign_error(error, "only the admitted socketcan_netdev API is supported");
      return false;
    }
    if (config.owner_lock_directory != "/run/lock") {
      assign_error(error, "dual CAN owner must use the admitted /run/lock domain");
      return false;
    }
    if (config.steering_interface.empty() || config.drive_lift_interface.empty()) {
      assign_error(error, "both SocketCAN interface names are required");
      return false;
    }
    if (config.steering_interface == config.drive_lift_interface) {
      assign_error(error, "steering and drive/lift interfaces must be distinct");
      return false;
    }
    if (config.steering_bitrate == 0U || config.drive_lift_bitrate == 0U) {
      assign_error(error, "both configured CAN bitrates must be nonzero");
      return false;
    }
    return true;
  } catch (...) {
    assign_error(error, "transport configuration validation failed closed");
    return false;
  }
}

std::optional<ReceiveFilterContract> receive_filter_contract(CanBusRole bus) noexcept
{
  ReceiveFilterContract contract;
  switch (bus) {
    case CanBusRole::kSteering:
      contract.identifiers = {
        kSteeringFeedbackId, kForkHeightPdoId, kHeightResponseId,
        kControlPrefixId};
      contract.count = 4U;
      return contract;
    case CanBusRole::kDriveLift:
      contract.identifiers = {
        kTractionFeedbackId, kFaultFeedbackId, kBatteryFeedbackId, 0U};
      contract.count = 3U;
      return contract;
    default:
      return std::nullopt;
  }
}

SocketCanFrameImage encode_socketcan_frame(const CanFrame & frame)
{
  if (frame.id > CAN_SFF_MASK || frame.dlc > CAN_MAX_DLEN) {
    throw std::invalid_argument("only standard Classic CAN data frames are writable");
  }
  return {frame.id, frame.dlc, frame.data};
}

std::optional<CanFrame> decode_socketcan_frame_image(
  const SocketCanFrameImage & frame) noexcept
{
  if ((frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0U ||
    frame.can_id > CAN_SFF_MASK || frame.can_dlc > CAN_MAX_DLEN)
  {
    return std::nullopt;
  }
  CanFrame output;
  output.id = static_cast<std::uint16_t>(frame.can_id);
  output.dlc = frame.can_dlc;
  output.data = frame.data;
  return output;
}

std::optional<DualSocketCanTransport> DualSocketCanTransport::try_open(
  const DualCanTransportConfig & config, DualCanOwnerLease lease,
  std::string * error) noexcept
{
  int steering = -1;
  int drive_lift = -1;
  try {
    assign_error(error, "");
    std::string validation_error;
    if (!valid_socketcan_transport_config(config, &validation_error)) {
      assign_error(error, validation_error);
      return std::nullopt;
    }
    if (!lease.owns_pair()) {
      assign_error(error, "dual SocketCAN open requires an active pair owner lease");
      return std::nullopt;
    }

    std::string open_error;
    steering = open_bound_socket(
      config.steering_interface, CanBusRole::kSteering, open_error);
    if (steering < 0) {
      assign_error(error, open_error);
      return std::nullopt;
    }
    drive_lift = open_bound_socket(
      config.drive_lift_interface, CanBusRole::kDriveLift, open_error);
    if (drive_lift < 0) {
      close_descriptor(steering);
      assign_error(error, open_error);
      return std::nullopt;
    }
    return DualSocketCanTransport(steering, drive_lift, std::move(lease));
  } catch (const std::exception & exception) {
    close_descriptor(steering);
    close_descriptor(drive_lift);
    assign_error(error, std::string("dual SocketCAN open failed closed: ") + exception.what());
  } catch (...) {
    close_descriptor(steering);
    close_descriptor(drive_lift);
    assign_error(error, "dual SocketCAN open failed closed: unknown error");
  }
  return std::nullopt;
}

DualSocketCanTransport::DualSocketCanTransport(
  int steering_descriptor, int drive_lift_descriptor,
  DualCanOwnerLease lease) noexcept
: steering_descriptor_(steering_descriptor),
  drive_lift_descriptor_(drive_lift_descriptor),
  lease_(std::move(lease))
{
}

DualSocketCanTransport::~DualSocketCanTransport()
{
  close();
}

DualSocketCanTransport::DualSocketCanTransport(
  DualSocketCanTransport && other) noexcept
: steering_descriptor_(other.steering_descriptor_),
  drive_lift_descriptor_(other.drive_lift_descriptor_),
  lease_(std::move(other.lease_))
{
  other.steering_descriptor_ = -1;
  other.drive_lift_descriptor_ = -1;
  other.lease_.reset();
}

DualSocketCanTransport & DualSocketCanTransport::operator=(
  DualSocketCanTransport && other) noexcept
{
  if (this != &other) {
    close();
    steering_descriptor_ = other.steering_descriptor_;
    drive_lift_descriptor_ = other.drive_lift_descriptor_;
    lease_ = std::move(other.lease_);
    other.steering_descriptor_ = -1;
    other.drive_lift_descriptor_ = -1;
    other.lease_.reset();
  }
  return *this;
}

bool DualSocketCanTransport::owns_pair() const noexcept
{
  return steering_descriptor_ >= 0 && drive_lift_descriptor_ >= 0 &&
         lease_.has_value() && lease_->owns_pair();
}

TransportSendResult DualSocketCanTransport::send(
  CanBusRole bus, const CanFrame & frame) noexcept
{
  if (!owns_pair()) {
    return {false, ENOTCONN};
  }
  try {
    const int output_descriptor = descriptor(bus);
    if (output_descriptor < 0) {
      return {false, EINVAL};
    }
    const auto image = encode_socketcan_frame(frame);
    can_frame linux_frame{};
    linux_frame.can_id = image.can_id;
    linux_frame.can_dlc = image.can_dlc;
    std::memcpy(linux_frame.data, image.data.data(), image.data.size());
    const auto written = ::write(output_descriptor, &linux_frame, sizeof(linux_frame));
    if (written != static_cast<ssize_t>(sizeof(linux_frame))) {
      return {false, written < 0 ? errno : EIO};
    }
    return {true, 0};
  } catch (...) {
    return {false, EINVAL};
  }
}

TransportReceiveResult DualSocketCanTransport::receive(CanBusRole bus) noexcept
{
  TransportReceiveResult result;
  result.bus = bus;
  if (!owns_pair()) {
    result.kind = TransportReceiveKind::kIoFailure;
    result.system_error = ENOTCONN;
    return result;
  }

  const int input_descriptor = descriptor(bus);
  if (input_descriptor < 0) {
    result.kind = TransportReceiveKind::kIoFailure;
    result.system_error = EINVAL;
    return result;
  }

  can_frame linux_frame{};
  const auto received = ::read(input_descriptor, &linux_frame, sizeof(linux_frame));
  if (received < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
    result.kind = TransportReceiveKind::kWouldBlock;
    return result;
  }
  if (received != static_cast<ssize_t>(sizeof(linux_frame))) {
    result.kind = TransportReceiveKind::kIoFailure;
    result.system_error = received < 0 ? errno : EIO;
    return result;
  }
  if ((linux_frame.can_id & CAN_ERR_FLAG) != 0U) {
    result.kind = TransportReceiveKind::kError;
    result.error_class_mask = linux_frame.can_id & CAN_ERR_MASK;
    result.bus_off = (result.error_class_mask & CAN_ERR_BUSOFF) != 0U;
    return result;
  }

  SocketCanFrameImage image;
  image.can_id = linux_frame.can_id;
  image.can_dlc = linux_frame.can_dlc;
  std::memcpy(image.data.data(), linux_frame.data, image.data.size());
  result.frame = decode_socketcan_frame_image(image);
  result.kind = result.frame.has_value() ?
    TransportReceiveKind::kData : TransportReceiveKind::kUnsupportedFrame;
  return result;
}

void DualSocketCanTransport::close() noexcept
{
  // Close both writable descriptors before releasing the host-wide lease, so
  // a successor can never overlap this process's final live socket lifetime.
  close_descriptor(steering_descriptor_);
  close_descriptor(drive_lift_descriptor_);
  lease_.reset();
}

int DualSocketCanTransport::descriptor(CanBusRole bus) const noexcept
{
  switch (bus) {
    case CanBusRole::kSteering:
      return steering_descriptor_;
    case CanBusRole::kDriveLift:
      return drive_lift_descriptor_;
    default:
      return -1;
  }
}

}  // namespace tjy_forklift_hardware
