#ifndef TJY_FORKLIFT_SAFETY__TARGET_PALLET_FILTER_HPP_
#define TJY_FORKLIFT_SAFETY__TARGET_PALLET_FILTER_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include <builtin_interfaces/msg/time.hpp>
#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_interfaces/msg/mission_load_state.hpp"
#include "tjy_forklift_interfaces/msg/pallet_face_observation.hpp"
#include "tjy_forklift_interfaces/msg/pallet_target_evidence.hpp"
#include "tjy_forklift_safety/near_field_guard.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_safety
{

// 当前目标托盘在base_footprint中的有限矩形。它只用于识别目标本体，不能
// 改变普通障碍停车距离，也不能作为定位或路径规划输入。
struct TargetPalletExclusion
{
  double center_x_m{};
  double center_y_m{};
  double yaw_rad{};
  double half_length_m{};
  double half_width_m{};

  bool contains(const Point2 & point) const noexcept;
};

struct TargetPalletFilterConfig
{
  std::string base_frame;
  std::chrono::nanoseconds mission_timeout{};
  std::chrono::nanoseconds observation_timeout{};
  double pallet_length_m{};
  double pallet_width_m{};
  double margin_m{};
  std::chrono::nanoseconds tracking_timeout{};
  std::chrono::nanoseconds pose_timeout{};
  double tracking_uncertainty_m{};
};

TargetPalletFilterConfig make_target_pallet_filter_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_sensors::SensorConfiguration & sensors,
  const tjy_forklift_config::MissionConfiguration & mission);

// 目标只来自实时D435i或同一插退叉融合器的有界几何。后者绑定任务修订/动作，
// 源过期或撤销后不可回退到旧相机帧；不在Safety复制位移估计器。
class TargetPalletFilter final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  explicit TargetPalletFilter(TargetPalletFilterConfig config);

  bool observe_mission(
    const tjy_forklift_interfaces::msg::MissionLoadState & message,
    const builtin_interfaces::msg::Time & ros_now, TimePoint received_at) noexcept;
  bool observe_observation(
    const tjy_forklift_interfaces::msg::PalletFaceObservation & message,
    const builtin_interfaces::msg::Time & ros_now, TimePoint received_at) noexcept;
  bool observe_tracking(
    const tjy_forklift_interfaces::msg::PalletTargetEvidence & message,
    const builtin_interfaces::msg::Time & ros_now, TimePoint received_at) noexcept;
  std::optional<TargetPalletExclusion> exclusion(TimePoint now) const noexcept;

private:
  struct MissionSample
  {
    TimePoint stamp{};
    std::uint64_t task_epoch{};
    std::uint64_t revision{};
    bool station_1_pickup{};
    bool dropoff{};
    std::uint32_t station_id{};
  };

  struct ObservationSample
  {
    TimePoint stamp{};
    double face_x_m{};
    double face_y_m{};
    double yaw_rad{};
  };

  TargetPalletFilterConfig config_;
  std::optional<tjy_forklift_interfaces::msg::PalletTargetEvidence> tracking_;
  std::optional<TimePoint> tracking_received_at_;
  std::optional<TimePoint> tracking_pose_at_;
  std::optional<TimePoint> tracking_source_at_;
  std::uint64_t highest_mission_epoch_{};
  std::uint64_t highest_mission_revision_{};
  std::uint64_t highest_action_token_{};
  std::int64_t last_tracking_source_ns_{};
  bool tracking_seen_{};
  std::optional<MissionSample> mission_;
  std::optional<ObservationSample> observation_;
  std::optional<std::int64_t> last_mission_source_ns_;
  std::optional<std::int64_t> last_observation_source_ns_;
  std::uint64_t last_observation_revision_{};
};

}  // namespace tjy_forklift_safety

#endif  // TJY_FORKLIFT_SAFETY__TARGET_PALLET_FILTER_HPP_
