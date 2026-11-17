#ifndef TJY_FORKLIFT_HARDWARE__RTNETLINK_CAN_MONITOR_HPP_
#define TJY_FORKLIFT_HARDWARE__RTNETLINK_CAN_MONITOR_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

#include "tjy_forklift_hardware/hardware_runtime_config.hpp"
#include "tjy_forklift_hardware/health_supervisor.hpp"

namespace tjy_forklift_hardware
{

struct CanLinkMonitorTarget
{
  CanBusRole bus{CanBusRole::kSteering};
  int interface_index{};
  std::string interface_name;
  std::uint32_t expected_bitrate{};
};

enum class CanLinkMonitorReceiveKind
{
  kSnapshots,
  kIgnored,
  kWouldBlock,
  kKernelError,
  kMalformed,
  kIoFailure,
};

constexpr std::size_t kMaximumLinkSnapshotsPerDatagram = 16U;

struct CanLinkMonitorReceiveResult
{
  CanLinkMonitorReceiveKind kind{CanLinkMonitorReceiveKind::kIgnored};
  std::array<LinkSnapshot, kMaximumLinkSnapshotsPerDatagram> snapshots{};
  std::size_t count{};
  int system_error{};
};

// Decodes one complete NETLINK_ROUTE datagram without opening a socket. Target
// RTM_NEWLINK records must prove the exact interface name, CAN link kind,
// current CAN state and cumulative CAN-specific counters. Ambiguous records
// fail closed instead of being converted to an optimistic link snapshot.
CanLinkMonitorReceiveResult decode_rtnetlink_can_datagram(
  const std::uint8_t * bytes, std::size_t size,
  const std::array<CanLinkMonitorTarget, 2> & targets) noexcept;

class OwnedCanLinkMonitor
{
public:
  virtual ~OwnedCanLinkMonitor() = default;
  virtual bool valid() const noexcept = 0;
  virtual CanLinkMonitorReceiveResult receive() noexcept = 0;
};

// Read-only Linux link monitor for the two admitted SocketCAN netdevices. It
// opens NETLINK_ROUTE, never PF_CAN, and can neither change a link nor transmit
// a CAN frame. Initial RTM_GETLINK requests and RTMGRP_LINK notifications share
// the same strict decoder used by offline tests.
class RtnetlinkCanMonitor final : public OwnedCanLinkMonitor
{
public:
  static std::optional<RtnetlinkCanMonitor> try_open(
    const DualCanTransportConfig & config,
    std::string * error = nullptr) noexcept;

  ~RtnetlinkCanMonitor();
  RtnetlinkCanMonitor(RtnetlinkCanMonitor && other) noexcept;
  RtnetlinkCanMonitor & operator=(RtnetlinkCanMonitor && other) noexcept;
  RtnetlinkCanMonitor(const RtnetlinkCanMonitor &) = delete;
  RtnetlinkCanMonitor & operator=(const RtnetlinkCanMonitor &) = delete;

  bool valid() const noexcept override;
  CanLinkMonitorReceiveResult receive() noexcept override;

private:
  RtnetlinkCanMonitor(
    int descriptor, std::array<CanLinkMonitorTarget, 2> targets) noexcept;
  void close() noexcept;

  int descriptor_{-1};
  std::array<CanLinkMonitorTarget, 2> targets_;
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__RTNETLINK_CAN_MONITOR_HPP_
