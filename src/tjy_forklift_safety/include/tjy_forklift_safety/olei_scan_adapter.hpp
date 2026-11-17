#ifndef TJY_FORKLIFT_SAFETY__OLEI_SCAN_ADAPTER_HPP_
#define TJY_FORKLIFT_SAFETY__OLEI_SCAN_ADAPTER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_safety/near_field_guard.hpp"
#include "tjy_forklift_safety/target_pallet_filter.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_safety
{

// This is a subscription contract, not a second configuration surface. Every
// value is copied from sensors.yaml and is intended to create exactly one ROS
// LaserScan subscription for each physical OLEI unit.
struct OleiSubscriptionSpec
{
  SensorIndex sensor{};
  std::string name;
  std::string topic;
  std::string frame_id;
  // Inversion is applied by the admitted OLEI driver before LaserScan publish.
  // It is exposed for driver wiring/verification and must not be applied again.
  bool driver_inverted{};
};

enum class ScanRejectReason
{
  kNone,
  kSensorIndex,
  kFrameMismatch,
  kInvalidSourceStamp,
  kSourceStampRegressed,
  kSourceStampInFuture,
  kClockMappingFailed,
  kInvalidScanGeometry,
};

struct ScanUpdateResult
{
  bool accepted{false};
  ScanRejectReason reason{ScanRejectReason::kNone};
  std::size_t input_ray_count{};
  std::size_t finite_in_range_count{};
  std::size_t fixed_echo_filtered_count{};
  std::size_t target_pallet_filtered_count{};
  std::size_t output_point_count{};
};

// The complete SafetyGate also carries hardware-derived stationary fields.
// This contribution deliberately contains only the OLEI-owned fields so the
// later gate aggregator cannot accidentally invent vehicle feedback.
struct NearFieldSafetyGateContribution
{
  bool motion_permitted{false};
  std::uint32_t hard_hold_mask{};
  std::uint64_t gate_revision{};
  std::array<bool, kOleiSensorCount> sensor_fresh{};
  std::array<std::size_t, kOleiSensorCount> retained_point_count{};
  bool obstacle_clear_pending{false};
};

// Pure ROS-message adapter. It opens no topic, ROS context, sensor, network or
// vehicle interface. Callers must serialize update/evaluate calls.
class OleiScanAdapter final
{
public:
  using TimePoint = NearFieldGuard::TimePoint;

  OleiScanAdapter(
    const tjy_forklift_sensors::SensorConfiguration & sensors,
    const tjy_forklift_config::VehicleConfiguration & vehicle);

  const std::array<OleiSubscriptionSpec, kOleiSensorCount> & subscriptions() const noexcept;

  // ros_now and received_at must describe the same callback instant. The
  // source stamp is mapped into the steady-clock domain, so queued old scans
  // cannot refresh the guard merely because their callback arrived recently.
  ScanUpdateResult update(
    SensorIndex sensor, const sensor_msgs::msg::LaserScan & scan,
    const builtin_interfaces::msg::Time & ros_now, TimePoint received_at,
    const std::optional<TargetPalletExclusion> & target_exclusion = std::nullopt);

  NearFieldSafetyGateContribution evaluate(
    TimePoint now, TravelDirection direction, LoadState load_state);

private:
  struct SensorAdapterConfig
  {
    std::string frame_id;
    tjy_forklift_sensors::BaseExtrinsic extrinsic;
    std::vector<tjy_forklift_sensors::EchoSector> fixed_echo_sectors;
    std::vector<tjy_forklift_sensors::EchoBox> fixed_echo_boxes_base;
    std::optional<std::int64_t> last_source_stamp_ns;
  };

  static std::size_t index_of(SensorIndex sensor) noexcept;
  static NearFieldConfig make_guard_config(
    const tjy_forklift_sensors::SensorConfiguration & sensors,
    const tjy_forklift_config::VehicleConfiguration & vehicle);

  std::array<OleiSubscriptionSpec, kOleiSensorCount> subscriptions_{};
  std::array<SensorAdapterConfig, kOleiSensorCount> adapters_{};
  NearFieldGuard guard_;
};

}  // namespace tjy_forklift_safety

#endif  // TJY_FORKLIFT_SAFETY__OLEI_SCAN_ADAPTER_HPP_
