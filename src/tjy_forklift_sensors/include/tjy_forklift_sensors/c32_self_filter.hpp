#ifndef TJY_FORKLIFT_SENSORS__C32_SELF_FILTER_HPP_
#define TJY_FORKLIFT_SENSORS__C32_SELF_FILTER_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_interfaces/msg/mission_load_state.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"
#include "tjy_forklift_sensors/scan_ground_filter.hpp"

namespace tjy_forklift_sensors
{

struct C32SelfFilterConfig
{
  std::string source_frame_id;
  std::string base_frame_id;
  std::string mission_load_state_topic;
  BaseExtrinsic c32_to_base;
  // 多边形坐标单位为米，均在base_footprint下；过滤多边形本身而非外接矩形，
  // 避免把凹形外轮廓附近的真实障碍误删。
  std::vector<tjy_forklift_config::FootprintPoint> empty_footprint;
  std::vector<tjy_forklift_config::FootprintPoint> loaded_footprint;
  double margin_m{};
  std::chrono::nanoseconds load_state_timeout{};
};

enum class C32LoadProfile
{
  // 任务载荷证据缺失、过期或非法时，只过滤确定属于空车本体的回波。
  // 载荷回波可能造成保守停障，但绝不能用推测的载货外形吞掉外部障碍。
  kConservativeEmpty,
  kAuthoritativeEmpty,
  kAuthoritativeLoaded,
};

struct C32LoadProfileDecision
{
  C32LoadProfile profile{C32LoadProfile::kConservativeEmpty};

  bool authoritative() const noexcept
  {
    return profile != C32LoadProfile::kConservativeEmpty;
  }
};

// 只接收Mission发布的权威载荷心跳。消息时间戳不用于新鲜度判断；本机单调
// 接收时间与owner相同的租约决定是否允许采用载货过滤外形。
class C32MissionLoadInbox final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  C32MissionLoadInbox(
    std::string expected_frame_id, std::chrono::nanoseconds timeout);

  bool observe(
    const tjy_forklift_interfaces::msg::MissionLoadState & message,
    TimePoint received_at) noexcept;
  C32LoadProfileDecision evaluate(TimePoint now) noexcept;

private:
  void clear_authority() noexcept;

  std::string expected_frame_id_;
  std::chrono::nanoseconds timeout_{};
  std::optional<tjy_forklift_interfaces::msg::MissionLoadState> latest_;
  std::optional<TimePoint> received_at_;
  std::optional<TimePoint> last_time_;
  // 同一任务epoch出现回退或矛盾后，不允许后续旧心跳重新授权载货过滤。
  // 只有Mission发出更高task_epoch，才证明进入了新的持久任务事实。
  std::optional<std::uint64_t> blocked_epoch_;
};

enum class C32SelfFilterStatus
{
  kAccepted,
  kInvalidConfiguration,
  kFrameMismatch,
  kUnsupportedEndianness,
  kMalformedLayout,
  kNonFiniteCoordinate,
};

struct C32SelfFilterResult
{
  C32SelfFilterStatus status{C32SelfFilterStatus::kMalformedLayout};
  sensor_msgs::msg::PointCloud2 cloud;
  std::size_t removed_points{};
  std::optional<ScanGroundPlane> ground_plane;

  bool publishable() const noexcept
  {
    return status == C32SelfFilterStatus::kAccepted;
  }
};

C32SelfFilterConfig make_c32_self_filter_config(
  const SensorConfiguration & sensors,
  const tjy_forklift_config::VehicleConfiguration & vehicle);

// Point records remain expressed in the original C32 frame. The reviewed C32
// extrinsic is used only to decide whether each return lies inside the selected
// vehicle/load XY column in base_footprint.
C32SelfFilterResult filter_c32_vehicle_returns(
  const sensor_msgs::msg::PointCloud2 & input,
  const C32SelfFilterConfig & config,
  C32LoadProfile load_profile = C32LoadProfile::kConservativeEmpty);

// Scan-only branch, after the vehicle filter. A ground plane is fitted in base
// coordinates while retained point records keep their original frame and bytes.
// Without a well-supported plane, all input returns remain in the scan branch.
C32SelfFilterResult filter_c32_scan_ground_returns(
  const sensor_msgs::msg::PointCloud2 & input,
  const C32SelfFilterConfig & vehicle_config,
  const ScanGroundFilterConfig & ground_config);

const char * c32_self_filter_status_name(C32SelfFilterStatus status) noexcept;

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__C32_SELF_FILTER_HPP_
