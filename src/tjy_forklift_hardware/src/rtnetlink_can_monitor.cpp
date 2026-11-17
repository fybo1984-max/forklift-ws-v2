#include "tjy_forklift_hardware/rtnetlink_can_monitor.hpp"

#include "tjy_forklift_hardware/socketcan_transport.hpp"

#include <linux/can/netlink.h>
#include <linux/if_link.h>
#include <linux/netlink.h>
#include <linux/rtnetlink.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <cstring>
#include <limits>
#include <string>
#include <utility>

namespace tjy_forklift_hardware
{
namespace
{

constexpr std::size_t kNetlinkReceiveBufferSize = 8192U;

void assign_error(std::string * output, const std::string & message) noexcept
{
  if (output == nullptr) {
    return;
  }
  try {
    *output = message;
  } catch (...) {
    // A diagnostic allocation failure must not convert a denied open to success.
  }
}

std::optional<CanLinkState> decode_state(std::uint32_t state) noexcept
{
  switch (state) {
    case CAN_STATE_ERROR_ACTIVE:
      return CanLinkState::kErrorActive;
    case CAN_STATE_ERROR_WARNING:
      return CanLinkState::kErrorWarning;
    case CAN_STATE_ERROR_PASSIVE:
      return CanLinkState::kErrorPassive;
    case CAN_STATE_BUS_OFF:
      return CanLinkState::kBusOff;
    case CAN_STATE_STOPPED:
      return CanLinkState::kStopped;
    case CAN_STATE_SLEEPING:
      return CanLinkState::kUnknown;
    default:
      return std::nullopt;
  }
}

const CanLinkMonitorTarget * find_target(
  int interface_index,
  const std::array<CanLinkMonitorTarget, 2> & targets) noexcept
{
  for (const auto & target : targets) {
    if (target.interface_index == interface_index) {
      return &target;
    }
  }
  return nullptr;
}

bool valid_target_bus(CanBusRole bus) noexcept
{
  return bus == CanBusRole::kSteering || bus == CanBusRole::kDriveLift;
}

bool copy_attribute(
  const rtattr * attribute, void * output, std::size_t output_size) noexcept
{
  if (attribute == nullptr || output == nullptr ||
    static_cast<std::size_t>(RTA_PAYLOAD(attribute)) != output_size)
  {
    return false;
  }
  std::memcpy(output, RTA_DATA(attribute), output_size);
  return true;
}

bool attribute_string_equals(
  const rtattr * attribute, const std::string & expected) noexcept
{
  if (attribute == nullptr || RTA_PAYLOAD(attribute) == 0U) {
    return false;
  }
  const auto * value = static_cast<const char *>(RTA_DATA(attribute));
  const auto length = static_cast<std::size_t>(RTA_PAYLOAD(attribute));
  const auto terminated_length = ::strnlen(value, length);
  return terminated_length < length && terminated_length == expected.size() &&
         std::memcmp(value, expected.data(), expected.size()) == 0;
}

struct ParsedLinkAttributes
{
  const rtattr * interface_name{};
  const rtattr * link_kind{};
  const rtattr * can_bittiming{};
  const rtattr * can_state{};
  const rtattr * can_ctrlmode{};
  const rtattr * can_xstats{};
  bool malformed{false};
};

void parse_can_info_data(
  const rtattr * data, ParsedLinkAttributes & parsed) noexcept
{
  int remaining = static_cast<int>(RTA_PAYLOAD(data));
  for (auto * attribute = static_cast<const rtattr *>(RTA_DATA(data));
    RTA_OK(attribute, remaining); attribute = RTA_NEXT(attribute, remaining))
  {
    const auto type = attribute->rta_type & NLA_TYPE_MASK;
    if (type == IFLA_CAN_BITTIMING) {
      if (parsed.can_bittiming != nullptr) {
        parsed.malformed = true;
        return;
      }
      parsed.can_bittiming = attribute;
    } else if (type == IFLA_CAN_STATE) {
      if (parsed.can_state != nullptr) {
        parsed.malformed = true;
        return;
      }
      parsed.can_state = attribute;
    } else if (type == IFLA_CAN_CTRLMODE) {
      if (parsed.can_ctrlmode != nullptr) {
        parsed.malformed = true;
        return;
      }
      parsed.can_ctrlmode = attribute;
    }
  }
  if (remaining != 0) {
    parsed.malformed = true;
  }
}

void parse_link_info(
  const rtattr * link_info, ParsedLinkAttributes & parsed) noexcept
{
  int remaining = static_cast<int>(RTA_PAYLOAD(link_info));
  for (auto * attribute = static_cast<const rtattr *>(RTA_DATA(link_info));
    RTA_OK(attribute, remaining); attribute = RTA_NEXT(attribute, remaining))
  {
    const auto type = attribute->rta_type & NLA_TYPE_MASK;
    if (type == IFLA_INFO_KIND) {
      if (parsed.link_kind != nullptr) {
        parsed.malformed = true;
        return;
      }
      parsed.link_kind = attribute;
    } else if (type == IFLA_INFO_DATA) {
      parse_can_info_data(attribute, parsed);
      if (parsed.malformed) {
        return;
      }
    } else if (type == IFLA_INFO_XSTATS) {
      if (parsed.can_xstats != nullptr) {
        parsed.malformed = true;
        return;
      }
      parsed.can_xstats = attribute;
    }
  }
  if (remaining != 0) {
    parsed.malformed = true;
  }
}

ParsedLinkAttributes parse_link_attributes(
  const nlmsghdr * header, const ifinfomsg * information) noexcept
{
  ParsedLinkAttributes parsed;
  int remaining = static_cast<int>(
    header->nlmsg_len - NLMSG_LENGTH(sizeof(ifinfomsg)));
  for (auto * attribute = IFLA_RTA(information);
    RTA_OK(attribute, remaining); attribute = RTA_NEXT(attribute, remaining))
  {
    const auto type = attribute->rta_type & NLA_TYPE_MASK;
    if (type == IFLA_IFNAME) {
      if (parsed.interface_name != nullptr) {
        parsed.malformed = true;
        return parsed;
      }
      parsed.interface_name = attribute;
    } else if (type == IFLA_LINKINFO) {
      parse_link_info(attribute, parsed);
      if (parsed.malformed) {
        return parsed;
      }
    }
  }
  if (remaining != 0) {
    parsed.malformed = true;
  }
  return parsed;
}

bool append_snapshot(
  CanLinkMonitorReceiveResult & result, const LinkSnapshot & snapshot) noexcept
{
  if (result.count >= result.snapshots.size()) {
    result.kind = CanLinkMonitorReceiveKind::kMalformed;
    result.count = 0U;
    return false;
  }
  result.snapshots[result.count++] = snapshot;
  return true;
}

bool send_get_link_request(
  int descriptor, int interface_index, std::uint32_t sequence,
  std::string & error) noexcept
{
  struct Request
  {
    nlmsghdr header;
    ifinfomsg information;
  } request{};
  request.header.nlmsg_len = NLMSG_LENGTH(sizeof(ifinfomsg));
  request.header.nlmsg_type = RTM_GETLINK;
  request.header.nlmsg_flags = NLM_F_REQUEST;
  request.header.nlmsg_seq = sequence;
  request.information.ifi_family = AF_UNSPEC;
  request.information.ifi_index = interface_index;

  sockaddr_nl kernel{};
  kernel.nl_family = AF_NETLINK;
  const auto sent = ::sendto(
    descriptor, &request, request.header.nlmsg_len, 0,
    reinterpret_cast<const sockaddr *>(&kernel), sizeof(kernel));
  if (sent != static_cast<ssize_t>(request.header.nlmsg_len)) {
    error = "RTM_GETLINK request failed: " + std::string(std::strerror(errno));
    return false;
  }
  return true;
}

}  // namespace

CanLinkMonitorReceiveResult decode_rtnetlink_can_datagram(
  const std::uint8_t * bytes, std::size_t size,
  const std::array<CanLinkMonitorTarget, 2> & targets) noexcept
{
  CanLinkMonitorReceiveResult result;
  if (bytes == nullptr || size < sizeof(nlmsghdr) ||
    size > static_cast<std::size_t>(std::numeric_limits<int>::max()) ||
    reinterpret_cast<std::uintptr_t>(bytes) % alignof(nlmsghdr) != 0U ||
    targets[0].interface_index <= 0 || targets[1].interface_index <= 0 ||
    targets[0].interface_index == targets[1].interface_index ||
    targets[0].interface_name.empty() || targets[1].interface_name.empty() ||
    targets[0].interface_name == targets[1].interface_name ||
    targets[0].expected_bitrate == 0U || targets[1].expected_bitrate == 0U ||
    !valid_target_bus(targets[0].bus) || !valid_target_bus(targets[1].bus) ||
    targets[0].bus == targets[1].bus)
  {
    result.kind = CanLinkMonitorReceiveKind::kMalformed;
    return result;
  }

  int remaining = static_cast<int>(size);
  for (auto * header = reinterpret_cast<const nlmsghdr *>(bytes);
    NLMSG_OK(header, remaining); header = NLMSG_NEXT(header, remaining))
  {
    if (header->nlmsg_type == NLMSG_NOOP || header->nlmsg_type == NLMSG_DONE) {
      continue;
    }
    if (header->nlmsg_type == NLMSG_OVERRUN) {
      result.kind = CanLinkMonitorReceiveKind::kIoFailure;
      result.system_error = ENOBUFS;
      result.count = 0U;
      return result;
    }
    if (header->nlmsg_type == NLMSG_ERROR) {
      if (header->nlmsg_len < NLMSG_LENGTH(sizeof(nlmsgerr))) {
        result.kind = CanLinkMonitorReceiveKind::kMalformed;
        result.count = 0U;
        return result;
      }
      nlmsgerr error{};
      std::memcpy(&error, NLMSG_DATA(header), sizeof(error));
      if (error.error != 0) {
        result.kind = CanLinkMonitorReceiveKind::kKernelError;
        result.system_error = error.error < 0 ? -error.error : error.error;
        result.count = 0U;
        return result;
      }
      continue;
    }
    if (header->nlmsg_type != RTM_NEWLINK && header->nlmsg_type != RTM_DELLINK) {
      continue;
    }
    if (header->nlmsg_len < NLMSG_LENGTH(sizeof(ifinfomsg))) {
      result.kind = CanLinkMonitorReceiveKind::kMalformed;
      result.count = 0U;
      return result;
    }

    const auto * information = static_cast<const ifinfomsg *>(NLMSG_DATA(header));
    const auto * target = find_target(information->ifi_index, targets);
    if (target == nullptr) {
      continue;
    }
    if (header->nlmsg_type == RTM_DELLINK) {
      if (!append_snapshot(
          result, {target->bus, CanLinkState::kStopped, {}}))
      {
        return result;
      }
      continue;
    }

    const auto parsed = parse_link_attributes(header, information);
    if (parsed.malformed ||
      !attribute_string_equals(parsed.interface_name, target->interface_name) ||
      !attribute_string_equals(parsed.link_kind, "can"))
    {
      result.kind = CanLinkMonitorReceiveKind::kMalformed;
      result.count = 0U;
      return result;
    }

    can_bittiming bittiming{};
    std::uint32_t raw_state{};
    can_ctrlmode ctrlmode{};
    can_device_stats stats{};
    if (!copy_attribute(
        parsed.can_bittiming, &bittiming, sizeof(bittiming)) ||
      !copy_attribute(parsed.can_state, &raw_state, sizeof(raw_state)) ||
      !copy_attribute(parsed.can_ctrlmode, &ctrlmode, sizeof(ctrlmode)) ||
      !copy_attribute(parsed.can_xstats, &stats, sizeof(stats)))
    {
      result.kind = CanLinkMonitorReceiveKind::kMalformed;
      result.count = 0U;
      return result;
    }
    const auto state = decode_state(raw_state);
    constexpr std::uint32_t kForbiddenControllerModes =
      CAN_CTRLMODE_LOOPBACK | CAN_CTRLMODE_LISTENONLY |
      CAN_CTRLMODE_ONE_SHOT | CAN_CTRLMODE_FD |
      CAN_CTRLMODE_PRESUME_ACK | CAN_CTRLMODE_FD_NON_ISO |
      CAN_CTRLMODE_CC_LEN8_DLC;
    const bool ready_state = state == CanLinkState::kErrorActive ||
      state == CanLinkState::kErrorWarning ||
      state == CanLinkState::kErrorPassive;
    if (!state.has_value() || bittiming.bitrate != target->expected_bitrate ||
      (ctrlmode.flags & kForbiddenControllerModes) != 0U ||
      (ready_state && (information->ifi_flags & IFF_UP) == 0U) ||
      !append_snapshot(
        result,
        {target->bus, *state,
          {stats.bus_error, stats.bus_off, stats.restarts}}))
    {
      if (result.kind != CanLinkMonitorReceiveKind::kMalformed) {
        result.kind = CanLinkMonitorReceiveKind::kMalformed;
        result.count = 0U;
      }
      return result;
    }
  }

  if (remaining != 0) {
    result.kind = CanLinkMonitorReceiveKind::kMalformed;
    result.count = 0U;
    return result;
  }
  result.kind = result.count == 0U ?
    CanLinkMonitorReceiveKind::kIgnored : CanLinkMonitorReceiveKind::kSnapshots;
  return result;
}

std::optional<RtnetlinkCanMonitor> RtnetlinkCanMonitor::try_open(
  const DualCanTransportConfig & config, std::string * error) noexcept
{
  int descriptor = -1;
  try {
    assign_error(error, "");
    std::string validation_error;
    if (!valid_socketcan_transport_config(config, &validation_error)) {
      assign_error(error, validation_error);
      return std::nullopt;
    }

    const auto steering_index = static_cast<int>(
      ::if_nametoindex(config.steering_interface.c_str()));
    const auto drive_lift_index = static_cast<int>(
      ::if_nametoindex(config.drive_lift_interface.c_str()));
    if (steering_index <= 0 || drive_lift_index <= 0 ||
      steering_index == drive_lift_index)
    {
      assign_error(error, "both distinct SocketCAN netdevices must exist");
      return std::nullopt;
    }

    descriptor = ::socket(
      AF_NETLINK, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, NETLINK_ROUTE);
    if (descriptor < 0) {
      assign_error(
        error, "NETLINK_ROUTE socket open failed: " +
        std::string(std::strerror(errno)));
      return std::nullopt;
    }
    sockaddr_nl local{};
    local.nl_family = AF_NETLINK;
    local.nl_groups = RTMGRP_LINK;
    if (::bind(
        descriptor, reinterpret_cast<const sockaddr *>(&local),
        sizeof(local)) != 0)
    {
      assign_error(
        error, "NETLINK_ROUTE bind failed: " +
        std::string(std::strerror(errno)));
      static_cast<void>(::close(descriptor));
      return std::nullopt;
    }

    std::string request_error;
    if (!send_get_link_request(descriptor, steering_index, 1U, request_error) ||
      !send_get_link_request(descriptor, drive_lift_index, 2U, request_error))
    {
      assign_error(error, request_error);
      static_cast<void>(::close(descriptor));
      return std::nullopt;
    }
    std::array<CanLinkMonitorTarget, 2> targets{{
      {CanBusRole::kSteering, steering_index, config.steering_interface,
        config.steering_bitrate},
      {CanBusRole::kDriveLift, drive_lift_index, config.drive_lift_interface,
        config.drive_lift_bitrate}}};
    return RtnetlinkCanMonitor(descriptor, std::move(targets));
  } catch (...) {
    if (descriptor >= 0) {
      static_cast<void>(::close(descriptor));
    }
    assign_error(error, "NETLINK_ROUTE monitor open failed closed");
    return std::nullopt;
  }
}

RtnetlinkCanMonitor::RtnetlinkCanMonitor(
  int descriptor, std::array<CanLinkMonitorTarget, 2> targets) noexcept
: descriptor_(descriptor), targets_(std::move(targets))
{
}

RtnetlinkCanMonitor::~RtnetlinkCanMonitor()
{
  close();
}

RtnetlinkCanMonitor::RtnetlinkCanMonitor(
  RtnetlinkCanMonitor && other) noexcept
: descriptor_(other.descriptor_), targets_(std::move(other.targets_))
{
  other.descriptor_ = -1;
}

RtnetlinkCanMonitor & RtnetlinkCanMonitor::operator=(
  RtnetlinkCanMonitor && other) noexcept
{
  if (this != &other) {
    close();
    descriptor_ = other.descriptor_;
    targets_ = std::move(other.targets_);
    other.descriptor_ = -1;
  }
  return *this;
}

bool RtnetlinkCanMonitor::valid() const noexcept
{
  return descriptor_ >= 0;
}

CanLinkMonitorReceiveResult RtnetlinkCanMonitor::receive() noexcept
{
  CanLinkMonitorReceiveResult result;
  if (!valid()) {
    result.kind = CanLinkMonitorReceiveKind::kIoFailure;
    result.system_error = ENOTCONN;
    return result;
  }

  alignas(nlmsghdr) std::array<std::uint8_t, kNetlinkReceiveBufferSize> buffer{};
  sockaddr_nl source{};
  iovec vector{buffer.data(), buffer.size()};
  msghdr message{};
  message.msg_name = &source;
  message.msg_namelen = sizeof(source);
  message.msg_iov = &vector;
  message.msg_iovlen = 1U;
  const auto received = ::recvmsg(descriptor_, &message, MSG_DONTWAIT);
  if (received < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
    result.kind = CanLinkMonitorReceiveKind::kWouldBlock;
    return result;
  }
  if (received < 0) {
    result.kind = CanLinkMonitorReceiveKind::kIoFailure;
    result.system_error = errno;
    return result;
  }
  if (received == 0 || (message.msg_flags & MSG_TRUNC) != 0 ||
    source.nl_family != AF_NETLINK || source.nl_pid != 0U)
  {
    result.kind = CanLinkMonitorReceiveKind::kMalformed;
    return result;
  }
  return decode_rtnetlink_can_datagram(
    buffer.data(), static_cast<std::size_t>(received), targets_);
}

void RtnetlinkCanMonitor::close() noexcept
{
  if (descriptor_ >= 0) {
    static_cast<void>(::close(descriptor_));
    descriptor_ = -1;
  }
}

}  // namespace tjy_forklift_hardware
