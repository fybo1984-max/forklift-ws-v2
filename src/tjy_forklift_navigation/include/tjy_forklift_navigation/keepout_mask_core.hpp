#ifndef TJY_FORKLIFT_NAVIGATION__KEEPOUT_MASK_CORE_HPP_
#define TJY_FORKLIFT_NAVIGATION__KEEPOUT_MASK_CORE_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "nav_msgs/msg/map_meta_data.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav2_msgs/msg/costmap.hpp"

namespace tjy_forklift_navigation
{

struct KeepoutPoint
{
  // Coordinates are metres in the configured map frame.
  double x_m{};
  double y_m{};
};

struct KeepoutMaskRequest
{
  std::string map_frame;
  nav_msgs::msg::MapMetaData map_metadata;
  std::vector<KeepoutPoint> station_1_polygon_map;
  std::vector<KeepoutPoint> station_2_polygon_map;
  std::vector<KeepoutPoint> station_3_polygon_map;
  bool station_2_occupied{false};
  bool station_3_occupied{false};
  bool station_1_pickup_reserved{true};
};

enum class KeepoutMaskIssue : std::uint8_t
{
  kNone = 0U,
  kInvalidFrame,
  kInvalidMapMetadata,
  kInvalidStation1Polygon,
  kInvalidStation2Polygon,
  kInvalidStation3Polygon,
  kAllocationFailure,
};

struct KeepoutMaskResult
{
  // A missing mask is the fail-closed result. Runtime adapters must retain
  // their last valid mask and revoke motion permission rather than publishing
  // a default-constructed (apparently clear) OccupancyGrid.
  std::optional<nav_msgs::msg::OccupancyGrid> mask;
  KeepoutMaskIssue issue{KeepoutMaskIssue::kInvalidMapMetadata};
  const char * detail{"keepout mask is invalid"};
};

// Rasterizes the always-present station-1 target pallet and the two durable
// drop-off occupancy facts into the exact active map grid. Polygons are
// expressed in map-frame metres; the map origin may
// contain planar yaw. Occupied cells use the ROS OccupancyGrid value 100 and
// clear mask cells use 0. The function performs no ROS, filesystem, network,
// CAN, clock or vehicle operation.
KeepoutMaskResult make_keepout_mask(const KeepoutMaskRequest & request) noexcept;

// 当前占用格必须是lethal。未占用格允许普通障碍/unknown，由Nav2规划避让；
// 合成costmap无法区分真实障碍和历史filter，不把“未清空”升级为全车保持。
bool keepout_mask_applied_to_costmap(
  const nav_msgs::msg::OccupancyGrid & mask,
  const nav_msgs::msg::OccupancyGrid & reviewed_zones_mask,
  const nav2_msgs::msg::Costmap & global_costmap) noexcept;

}  // namespace tjy_forklift_navigation

#endif  // TJY_FORKLIFT_NAVIGATION__KEEPOUT_MASK_CORE_HPP_
