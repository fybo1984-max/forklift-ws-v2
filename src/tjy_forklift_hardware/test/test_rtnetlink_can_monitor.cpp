#include <gtest/gtest.h>

#include <linux/can/netlink.h>
#include <linux/if_link.h>
#include <linux/netlink.h>
#include <linux/rtnetlink.h>
#include <net/if.h>
#include <sys/socket.h>

#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "tjy_forklift_hardware/rtnetlink_can_monitor.hpp"

namespace hw = tjy_forklift_hardware;

namespace
{

std::array<hw::CanLinkMonitorTarget, 2> targets()
{
  return {{{hw::CanBusRole::kSteering, 11, "can_steering", 1000000U},
    {hw::CanBusRole::kDriveLift, 12, "can_drive_lift", 125000U}}};
}

class NetlinkMessageBuilder final
{
public:
  NetlinkMessageBuilder(std::uint16_t type, int interface_index)
  {
    bytes_.resize(NLMSG_LENGTH(sizeof(ifinfomsg)), 0U);
    auto * header = reinterpret_cast<nlmsghdr *>(bytes_.data());
    header->nlmsg_len = static_cast<std::uint32_t>(bytes_.size());
    header->nlmsg_type = type;
    auto * information = static_cast<ifinfomsg *>(NLMSG_DATA(header));
    information->ifi_family = AF_UNSPEC;
    information->ifi_index = interface_index;
    if (type == RTM_NEWLINK) {
      information->ifi_flags = IFF_UP;
    }
  }

  void add_attribute(std::uint16_t type, const void * value, std::size_t size)
  {
    const auto old_size = bytes_.size();
    const auto attribute_size = static_cast<std::size_t>(RTA_LENGTH(size));
    bytes_.resize(old_size + RTA_ALIGN(attribute_size), 0U);
    auto * attribute = reinterpret_cast<rtattr *>(bytes_.data() + old_size);
    attribute->rta_type = type;
    attribute->rta_len = static_cast<std::uint16_t>(attribute_size);
    if (size != 0U) {
      std::memcpy(RTA_DATA(attribute), value, size);
    }
    reinterpret_cast<nlmsghdr *>(bytes_.data())->nlmsg_len =
      static_cast<std::uint32_t>(bytes_.size());
  }

  void add_string(std::uint16_t type, const std::string & value)
  {
    add_attribute(type, value.c_str(), value.size() + 1U);
  }

  void set_interface_flags(std::uint32_t flags)
  {
    auto * header = reinterpret_cast<nlmsghdr *>(bytes_.data());
    auto * information = static_cast<ifinfomsg *>(NLMSG_DATA(header));
    information->ifi_flags = flags;
  }

  void add_can_link_info(
    std::uint32_t state, const can_device_stats & statistics,
    std::uint32_t bitrate, std::uint32_t controller_flags = 0U,
    const std::string & kind = "can")
  {
    std::vector<std::uint8_t> information;
    append_attribute(information, IFLA_INFO_KIND, kind.c_str(), kind.size() + 1U);

    std::vector<std::uint8_t> data;
    can_bittiming bittiming{};
    bittiming.bitrate = bitrate;
    append_attribute(
      data, IFLA_CAN_BITTIMING, &bittiming, sizeof(bittiming));
    append_attribute(data, IFLA_CAN_STATE, &state, sizeof(state));
    can_ctrlmode ctrlmode{};
    ctrlmode.flags = controller_flags;
    append_attribute(data, IFLA_CAN_CTRLMODE, &ctrlmode, sizeof(ctrlmode));
    append_attribute(
      information, IFLA_INFO_DATA | NLA_F_NESTED,
      data.data(), data.size());
    append_attribute(
      information, IFLA_INFO_XSTATS,
      &statistics, sizeof(statistics));
    add_attribute(
      IFLA_LINKINFO | NLA_F_NESTED, information.data(), information.size());
  }

  const std::vector<std::uint8_t> & bytes() const noexcept
  {
    return bytes_;
  }

private:
  static void append_attribute(
    std::vector<std::uint8_t> & destination, std::uint16_t type,
    const void * value, std::size_t size)
  {
    const auto old_size = destination.size();
    const auto attribute_size = static_cast<std::size_t>(RTA_LENGTH(size));
    destination.resize(old_size + RTA_ALIGN(attribute_size), 0U);
    auto * attribute = reinterpret_cast<rtattr *>(destination.data() + old_size);
    attribute->rta_type = type;
    attribute->rta_len = static_cast<std::uint16_t>(attribute_size);
    if (size != 0U) {
      std::memcpy(RTA_DATA(attribute), value, size);
    }
  }

  std::vector<std::uint8_t> bytes_;
};

std::vector<std::uint8_t> concatenate(
  const std::vector<std::uint8_t> & first,
  const std::vector<std::uint8_t> & second)
{
  std::vector<std::uint8_t> result = first;
  result.insert(result.end(), second.begin(), second.end());
  return result;
}

NetlinkMessageBuilder link_message(
  int interface_index, const std::string & name, std::uint32_t state,
  std::uint32_t bus_error, std::uint32_t bus_off, std::uint32_t restarts,
  std::uint32_t bitrate = 0U, std::uint32_t controller_flags = 0U)
{
  NetlinkMessageBuilder builder(RTM_NEWLINK, interface_index);
  builder.add_string(IFLA_IFNAME, name);
  can_device_stats statistics{};
  statistics.bus_error = bus_error;
  statistics.bus_off = bus_off;
  statistics.restarts = restarts;
  const auto expected_bitrate = bitrate != 0U ? bitrate :
    (interface_index == 11 ? 1000000U : 125000U);
  builder.add_can_link_info(
    state, statistics, expected_bitrate, controller_flags);
  return builder;
}

}  // namespace

TEST(RtnetlinkCanMonitor, DecodesBothExactRolesAndCumulativeCounters)
{
  const auto steering = link_message(
    11, "can_steering", CAN_STATE_ERROR_ACTIVE, 3U, 1U, 2U);
  const auto drive = link_message(
    12, "can_drive_lift", CAN_STATE_ERROR_WARNING, 5U, 4U, 6U);
  const auto datagram = concatenate(steering.bytes(), drive.bytes());

  const auto result = hw::decode_rtnetlink_can_datagram(
    datagram.data(), datagram.size(), targets());
  ASSERT_EQ(result.kind, hw::CanLinkMonitorReceiveKind::kSnapshots);
  ASSERT_EQ(result.count, 2U);
  EXPECT_EQ(result.snapshots[0].bus, hw::CanBusRole::kSteering);
  EXPECT_EQ(result.snapshots[0].state, hw::CanLinkState::kErrorActive);
  EXPECT_EQ(result.snapshots[0].counters.bus_error, 3U);
  EXPECT_EQ(result.snapshots[0].counters.bus_off, 1U);
  EXPECT_EQ(result.snapshots[0].counters.restarts, 2U);
  EXPECT_EQ(result.snapshots[1].bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(result.snapshots[1].state, hw::CanLinkState::kErrorWarning);
  EXPECT_EQ(result.snapshots[1].counters.bus_error, 5U);
  EXPECT_EQ(result.snapshots[1].counters.bus_off, 4U);
  EXPECT_EQ(result.snapshots[1].counters.restarts, 6U);
}

TEST(RtnetlinkCanMonitor, MapsPassiveBusOffStoppedAndSleepingFailClosed)
{
  for (const auto & expectation : std::array<std::pair<std::uint32_t, hw::CanLinkState>, 4>{{
      {CAN_STATE_ERROR_PASSIVE, hw::CanLinkState::kErrorPassive},
      {CAN_STATE_BUS_OFF, hw::CanLinkState::kBusOff},
      {CAN_STATE_STOPPED, hw::CanLinkState::kStopped},
      {CAN_STATE_SLEEPING, hw::CanLinkState::kUnknown}}})
  {
    const auto message = link_message(
      11, "can_steering", expectation.first, 0U, 0U, 0U);
    const auto result = hw::decode_rtnetlink_can_datagram(
      message.bytes().data(), message.bytes().size(), targets());
    ASSERT_EQ(result.kind, hw::CanLinkMonitorReceiveKind::kSnapshots);
    ASSERT_EQ(result.count, 1U);
    EXPECT_EQ(result.snapshots[0].state, expectation.second);
  }
}

TEST(RtnetlinkCanMonitor, IgnoresUnrelatedLinksButRejectsAmbiguousTarget)
{
  const auto unrelated = link_message(
    99, "can_other", CAN_STATE_ERROR_ACTIVE, 0U, 0U, 0U);
  auto result = hw::decode_rtnetlink_can_datagram(
    unrelated.bytes().data(), unrelated.bytes().size(), targets());
  EXPECT_EQ(result.kind, hw::CanLinkMonitorReceiveKind::kIgnored);
  EXPECT_EQ(result.count, 0U);

  const auto wrong_name = link_message(
    11, "can_swapped", CAN_STATE_ERROR_ACTIVE, 0U, 0U, 0U);
  result = hw::decode_rtnetlink_can_datagram(
    wrong_name.bytes().data(), wrong_name.bytes().size(), targets());
  EXPECT_EQ(result.kind, hw::CanLinkMonitorReceiveKind::kMalformed);

  NetlinkMessageBuilder wrong_kind(RTM_NEWLINK, 11);
  wrong_kind.add_string(IFLA_IFNAME, "can_steering");
  can_device_stats statistics{};
  wrong_kind.add_can_link_info(
    CAN_STATE_ERROR_ACTIVE, statistics, 1000000U, 0U, "vcan");
  result = hw::decode_rtnetlink_can_datagram(
    wrong_kind.bytes().data(), wrong_kind.bytes().size(), targets());
  EXPECT_EQ(result.kind, hw::CanLinkMonitorReceiveKind::kMalformed);

  NetlinkMessageBuilder missing_stats(RTM_NEWLINK, 11);
  missing_stats.add_string(IFLA_IFNAME, "can_steering");
  result = hw::decode_rtnetlink_can_datagram(
    missing_stats.bytes().data(), missing_stats.bytes().size(), targets());
  EXPECT_EQ(result.kind, hw::CanLinkMonitorReceiveKind::kMalformed);
}

TEST(RtnetlinkCanMonitor, RejectsWrongBitrateUnsafeModeAndDownReadyLink)
{
  auto wrong_bitrate = link_message(
    11, "can_steering", CAN_STATE_ERROR_ACTIVE, 0U, 0U, 0U, 125000U);
  auto result = hw::decode_rtnetlink_can_datagram(
    wrong_bitrate.bytes().data(), wrong_bitrate.bytes().size(), targets());
  EXPECT_EQ(result.kind, hw::CanLinkMonitorReceiveKind::kMalformed);

  auto listen_only = link_message(
    11, "can_steering", CAN_STATE_ERROR_ACTIVE, 0U, 0U, 0U,
    1000000U, CAN_CTRLMODE_LISTENONLY);
  result = hw::decode_rtnetlink_can_datagram(
    listen_only.bytes().data(), listen_only.bytes().size(), targets());
  EXPECT_EQ(result.kind, hw::CanLinkMonitorReceiveKind::kMalformed);

  auto down = link_message(
    11, "can_steering", CAN_STATE_ERROR_ACTIVE, 0U, 0U, 0U);
  down.set_interface_flags(0U);
  result = hw::decode_rtnetlink_can_datagram(
    down.bytes().data(), down.bytes().size(), targets());
  EXPECT_EQ(result.kind, hw::CanLinkMonitorReceiveKind::kMalformed);
}

TEST(RtnetlinkCanMonitor, SurfacesKernelErrorAndTruncation)
{
  std::vector<std::uint8_t> error_message(
    NLMSG_LENGTH(sizeof(nlmsgerr)), 0U);
  auto * header = reinterpret_cast<nlmsghdr *>(error_message.data());
  header->nlmsg_len = static_cast<std::uint32_t>(error_message.size());
  header->nlmsg_type = NLMSG_ERROR;
  auto * error = static_cast<nlmsgerr *>(NLMSG_DATA(header));
  error->error = -ENODEV;

  auto result = hw::decode_rtnetlink_can_datagram(
    error_message.data(), error_message.size(), targets());
  EXPECT_EQ(result.kind, hw::CanLinkMonitorReceiveKind::kKernelError);
  EXPECT_EQ(result.system_error, ENODEV);

  error_message.pop_back();
  result = hw::decode_rtnetlink_can_datagram(
    error_message.data(), error_message.size(), targets());
  EXPECT_EQ(result.kind, hw::CanLinkMonitorReceiveKind::kMalformed);

  std::vector<std::uint8_t> overrun(NLMSG_HDRLEN, 0U);
  header = reinterpret_cast<nlmsghdr *>(overrun.data());
  header->nlmsg_len = static_cast<std::uint32_t>(overrun.size());
  header->nlmsg_type = NLMSG_OVERRUN;
  result = hw::decode_rtnetlink_can_datagram(
    overrun.data(), overrun.size(), targets());
  EXPECT_EQ(result.kind, hw::CanLinkMonitorReceiveKind::kIoFailure);
  EXPECT_EQ(result.system_error, ENOBUFS);

  const auto aligned = link_message(
    11, "can_steering", CAN_STATE_ERROR_ACTIVE, 0U, 0U, 0U);
  std::vector<std::uint8_t> unaligned(aligned.bytes().size() + 1U, 0U);
  std::memcpy(
    unaligned.data() + 1U, aligned.bytes().data(), aligned.bytes().size());
  result = hw::decode_rtnetlink_can_datagram(
    unaligned.data() + 1U, aligned.bytes().size(), targets());
  EXPECT_EQ(result.kind, hw::CanLinkMonitorReceiveKind::kMalformed);
}

TEST(RtnetlinkCanMonitor, DeletedTargetBecomesStoppedInsteadOfDisappearing)
{
  NetlinkMessageBuilder removed(RTM_DELLINK, 12);
  const auto result = hw::decode_rtnetlink_can_datagram(
    removed.bytes().data(), removed.bytes().size(), targets());
  ASSERT_EQ(result.kind, hw::CanLinkMonitorReceiveKind::kSnapshots);
  ASSERT_EQ(result.count, 1U);
  EXPECT_EQ(result.snapshots[0].bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(result.snapshots[0].state, hw::CanLinkState::kStopped);
}

TEST(RtnetlinkCanMonitor, RejectsContradictoryTargetContract)
{
  const auto message = link_message(
    11, "can_steering", CAN_STATE_ERROR_ACTIVE, 0U, 0U, 0U);
  auto invalid = targets();
  invalid[1].interface_index = invalid[0].interface_index;
  auto result = hw::decode_rtnetlink_can_datagram(
    message.bytes().data(), message.bytes().size(), invalid);
  EXPECT_EQ(result.kind, hw::CanLinkMonitorReceiveKind::kMalformed);

  invalid = targets();
  invalid[1].bus = invalid[0].bus;
  result = hw::decode_rtnetlink_can_datagram(
    message.bytes().data(), message.bytes().size(), invalid);
  EXPECT_EQ(result.kind, hw::CanLinkMonitorReceiveKind::kMalformed);

  invalid = targets();
  invalid[0].bus = static_cast<hw::CanBusRole>(99);
  result = hw::decode_rtnetlink_can_datagram(
    message.bytes().data(), message.bytes().size(), invalid);
  EXPECT_EQ(result.kind, hw::CanLinkMonitorReceiveKind::kMalformed);
}
