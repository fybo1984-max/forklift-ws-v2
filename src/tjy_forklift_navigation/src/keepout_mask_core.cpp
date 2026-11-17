#include "tjy_forklift_navigation/keepout_mask_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <new>
#include <utility>
#include <vector>

namespace tjy_forklift_navigation
{
namespace
{

constexpr std::int8_t kMaskClear = 0;
constexpr std::int8_t kMaskOccupied = 100;
// nav2_costmap_2d/cost_values.hpp中的标准raw costmap编码。
constexpr std::uint8_t kNav2LethalObstacle = 254U;

bool finite(double value) noexcept
{
  return std::isfinite(value);
}

bool valid_frame(const std::string & frame) noexcept
{
  if (frame.empty() || frame.front() == '/') {
    return false;
  }
  return std::all_of(frame.begin(), frame.end(), [](unsigned char value) {
    return value > 0x20U && value != 0x7fU;
  });
}

struct GridGeometry
{
  double resolution{};
  double origin_x{};
  double origin_y{};
  double cos_yaw{1.0};
  double sin_yaw{};
  double width_m{};
  double height_m{};
  std::uint32_t width{};
  std::uint32_t height{};
  std::size_t cells{};
};

std::optional<GridGeometry> grid_geometry(
  const nav_msgs::msg::MapMetaData & metadata) noexcept
{
  const auto & position = metadata.origin.position;
  const auto & orientation = metadata.origin.orientation;
  if (!finite(metadata.resolution) || metadata.resolution <= 0.0F ||
    metadata.width == 0U || metadata.height == 0U ||
    !finite(position.x) || !finite(position.y) || !finite(position.z) ||
    !finite(orientation.x) || !finite(orientation.y) ||
    !finite(orientation.z) || !finite(orientation.w))
  {
    return std::nullopt;
  }

  // Occupancy grids are planar. This numerical tolerance only absorbs
  // quaternion roundoff; it is not a vehicle or site parameter.
  constexpr double kPlanarTolerance = 1.0e-9;
  if (std::abs(position.z) > kPlanarTolerance ||
    std::abs(orientation.x) > kPlanarTolerance ||
    std::abs(orientation.y) > kPlanarTolerance)
  {
    return std::nullopt;
  }
  const double yaw_norm = std::hypot(orientation.z, orientation.w);
  if (!finite(yaw_norm) || yaw_norm <= std::numeric_limits<double>::epsilon()) {
    return std::nullopt;
  }
  const double z = orientation.z / yaw_norm;
  const double w = orientation.w / yaw_norm;
  const double yaw = 2.0 * std::atan2(z, w);

  const std::size_t width = metadata.width;
  const std::size_t height = metadata.height;
  if (width > std::numeric_limits<std::size_t>::max() / height) {
    return std::nullopt;
  }
  const std::size_t cells = width * height;
  const double width_m = static_cast<double>(metadata.width) * metadata.resolution;
  const double height_m = static_cast<double>(metadata.height) * metadata.resolution;
  if (!finite(width_m) || !finite(height_m) || width_m <= 0.0 || height_m <= 0.0) {
    return std::nullopt;
  }
  return GridGeometry{
    metadata.resolution, position.x, position.y, std::cos(yaw), std::sin(yaw),
    width_m, height_m, metadata.width, metadata.height, cells};
}

KeepoutPoint to_grid_local(const KeepoutPoint & point, const GridGeometry & grid) noexcept
{
  const double x = point.x_m - grid.origin_x;
  const double y = point.y_m - grid.origin_y;
  // Inverse planar transform from map frame to the occupancy-grid axes.
  return {
    grid.cos_yaw * x + grid.sin_yaw * y,
    -grid.sin_yaw * x + grid.cos_yaw * y};
}

double cross(
  const KeepoutPoint & first, const KeepoutPoint & second,
  const KeepoutPoint & third) noexcept
{
  return (second.x_m - first.x_m) * (third.y_m - first.y_m) -
         (second.y_m - first.y_m) * (third.x_m - first.x_m);
}

bool same_point(const KeepoutPoint & left, const KeepoutPoint & right) noexcept
{
  return left.x_m == right.x_m && left.y_m == right.y_m;
}

bool between(double value, double first, double second) noexcept
{
  return value >= std::min(first, second) && value <= std::max(first, second);
}

bool on_segment(
  const KeepoutPoint & first, const KeepoutPoint & second,
  const KeepoutPoint & point) noexcept
{
  return cross(first, second, point) == 0.0 &&
         between(point.x_m, first.x_m, second.x_m) &&
         between(point.y_m, first.y_m, second.y_m);
}

int sign(double value) noexcept
{
  return (value > 0.0) - (value < 0.0);
}

bool segments_intersect(
  const KeepoutPoint & a, const KeepoutPoint & b,
  const KeepoutPoint & c, const KeepoutPoint & d) noexcept
{
  const double ab_c = cross(a, b, c);
  const double ab_d = cross(a, b, d);
  const double cd_a = cross(c, d, a);
  const double cd_b = cross(c, d, b);
  if (sign(ab_c) != sign(ab_d) && sign(cd_a) != sign(cd_b)) {
    return true;
  }
  return (ab_c == 0.0 && on_segment(a, b, c)) ||
         (ab_d == 0.0 && on_segment(a, b, d)) ||
         (cd_a == 0.0 && on_segment(c, d, a)) ||
         (cd_b == 0.0 && on_segment(c, d, b));
}

bool simple_polygon(const std::vector<KeepoutPoint> & polygon) noexcept
{
  if (polygon.size() < 3U) {
    return false;
  }
  double doubled_area = 0.0;
  for (std::size_t index = 0U; index < polygon.size(); ++index) {
    const auto & current = polygon[index];
    const auto & next = polygon[(index + 1U) % polygon.size()];
    if (!finite(current.x_m) || !finite(current.y_m) || same_point(current, next)) {
      return false;
    }
    doubled_area += current.x_m * next.y_m - next.x_m * current.y_m;
  }
  if (!finite(doubled_area) || doubled_area == 0.0) {
    return false;
  }

  const std::size_t edges = polygon.size();
  for (std::size_t first = 0U; first < edges; ++first) {
    const std::size_t first_next = (first + 1U) % edges;
    for (std::size_t second = first + 1U; second < edges; ++second) {
      const std::size_t second_next = (second + 1U) % edges;
      if (first == second || first_next == second || second_next == first) {
        continue;
      }
      if (segments_intersect(
          polygon[first], polygon[first_next],
          polygon[second], polygon[second_next]))
      {
        return false;
      }
    }
  }
  return true;
}

enum class ClipSide
{
  kLeft,
  kRight,
  kBottom,
  kTop,
};

bool inside(const KeepoutPoint & point, ClipSide side, double value) noexcept
{
  switch (side) {
    case ClipSide::kLeft: return point.x_m >= value;
    case ClipSide::kRight: return point.x_m <= value;
    case ClipSide::kBottom: return point.y_m >= value;
    case ClipSide::kTop: return point.y_m <= value;
  }
  return false;
}

KeepoutPoint intersection(
  const KeepoutPoint & first, const KeepoutPoint & second,
  ClipSide side, double value) noexcept
{
  if (side == ClipSide::kLeft || side == ClipSide::kRight) {
    const double ratio = (value - first.x_m) / (second.x_m - first.x_m);
    return {value, first.y_m + ratio * (second.y_m - first.y_m)};
  }
  const double ratio = (value - first.y_m) / (second.y_m - first.y_m);
  return {first.x_m + ratio * (second.x_m - first.x_m), value};
}

std::vector<KeepoutPoint> clip(
  const std::vector<KeepoutPoint> & input, ClipSide side, double value)
{
  std::vector<KeepoutPoint> output;
  if (input.empty()) {
    return output;
  }
  output.reserve(input.size() + 1U);
  auto previous = input.back();
  bool previous_inside = inside(previous, side, value);
  for (const auto & current : input) {
    const bool current_inside = inside(current, side, value);
    if (current_inside != previous_inside) {
      output.push_back(intersection(previous, current, side, value));
    }
    if (current_inside) {
      output.push_back(current);
    }
    previous = current;
    previous_inside = current_inside;
  }
  return output;
}

double polygon_area(const std::vector<KeepoutPoint> & polygon) noexcept
{
  double doubled_area = 0.0;
  for (std::size_t index = 0U; index < polygon.size(); ++index) {
    const auto & current = polygon[index];
    const auto & next = polygon[(index + 1U) % polygon.size()];
    doubled_area += current.x_m * next.y_m - next.x_m * current.y_m;
  }
  return std::abs(doubled_area) * 0.5;
}

bool cell_has_positive_overlap(
  const std::vector<KeepoutPoint> & polygon,
  double x_min, double y_min, double resolution)
{
  auto clipped = clip(polygon, ClipSide::kLeft, x_min);
  clipped = clip(clipped, ClipSide::kRight, x_min + resolution);
  clipped = clip(clipped, ClipSide::kBottom, y_min);
  clipped = clip(clipped, ClipSide::kTop, y_min + resolution);
  if (clipped.size() < 3U) {
    return false;
  }
  const double numerical_area = std::numeric_limits<double>::epsilon() * 128.0 *
    std::max(1.0, resolution * resolution);
  return polygon_area(clipped) > numerical_area;
}

bool rasterize(
  const std::vector<KeepoutPoint> & polygon_map, const GridGeometry & grid,
  std::vector<std::int8_t> * cells)
{
  std::vector<KeepoutPoint> polygon;
  try {
    polygon.reserve(polygon_map.size());
    for (const auto & point : polygon_map) {
      if (!finite(point.x_m) || !finite(point.y_m)) {
        return false;
      }
      polygon.push_back(to_grid_local(point, grid));
    }
  } catch (...) {
    return false;
  }
  if (!simple_polygon(polygon)) {
    return false;
  }

  const auto x_bounds = std::minmax_element(
    polygon.begin(), polygon.end(),
    [](const auto & left, const auto & right) {return left.x_m < right.x_m;});
  const auto y_bounds = std::minmax_element(
    polygon.begin(), polygon.end(),
    [](const auto & left, const auto & right) {return left.y_m < right.y_m;});
  const double min_x = x_bounds.first->x_m;
  const double max_x = x_bounds.second->x_m;
  const double min_y = y_bounds.first->y_m;
  const double max_y = y_bounds.second->y_m;
  constexpr double kBoundsTolerance = 1.0e-9;
  if (min_x < -kBoundsTolerance || min_y < -kBoundsTolerance ||
    max_x > grid.width_m + kBoundsTolerance ||
    max_y > grid.height_m + kBoundsTolerance)
  {
    return false;
  }

  // Dormant zones still validate geometry, but need no full-grid scratch copy.
  if (cells == nullptr) {return true;}

  const auto lower_index = [&grid](double value, std::uint32_t limit) {
      const double bounded = std::clamp(value, 0.0, static_cast<double>(limit) * grid.resolution);
      return std::min<std::uint32_t>(
        static_cast<std::uint32_t>(std::floor(bounded / grid.resolution)), limit - 1U);
    };
  const auto upper_index = [&grid](double value, std::uint32_t limit) {
      const double bounded = std::clamp(value, 0.0, static_cast<double>(limit) * grid.resolution);
      const double cells_high = std::ceil(bounded / grid.resolution);
      const auto exclusive = static_cast<std::uint32_t>(std::max(1.0, cells_high));
      return std::min<std::uint32_t>(exclusive - 1U, limit - 1U);
    };
  const auto first_x = lower_index(min_x, grid.width);
  const auto last_x = upper_index(max_x, grid.width);
  const auto first_y = lower_index(min_y, grid.height);
  const auto last_y = upper_index(max_y, grid.height);
  for (std::uint32_t y = first_y; y <= last_y; ++y) {
    for (std::uint32_t x = first_x; x <= last_x; ++x) {
      if (cell_has_positive_overlap(
          polygon, static_cast<double>(x) * grid.resolution,
          static_cast<double>(y) * grid.resolution, grid.resolution))
      {
        (*cells)[static_cast<std::size_t>(y) * grid.width + x] = kMaskOccupied;
      }
    }
  }
  return true;
}

KeepoutMaskResult invalid(KeepoutMaskIssue issue, const char * detail) noexcept
{
  KeepoutMaskResult output;
  output.issue = issue;
  output.detail = detail;
  return output;
}

}  // namespace

KeepoutMaskResult make_keepout_mask(const KeepoutMaskRequest & request) noexcept
{
  if (!valid_frame(request.map_frame)) {
    return invalid(KeepoutMaskIssue::kInvalidFrame, "map frame is invalid");
  }
  const auto grid = grid_geometry(request.map_metadata);
  if (!grid.has_value()) {
    return invalid(KeepoutMaskIssue::kInvalidMapMetadata, "active map metadata is invalid");
  }

  try {
    nav_msgs::msg::OccupancyGrid mask;
    mask.header.frame_id = request.map_frame;
    mask.info = request.map_metadata;
    mask.data.assign(grid->cells, kMaskClear);

    // All polygons are validated even while inactive. A malformed dormant zone
    // must not become an unreviewed clear mask when the next drop-off activates it.
    if (!rasterize(request.station_1_polygon_map, *grid,
        request.station_1_pickup_reserved ? &mask.data : nullptr)) {
      return invalid(KeepoutMaskIssue::kInvalidStation1Polygon,
        "station 1 keepout polygon is invalid or outside the active map");
    }
    if (!rasterize(request.station_2_polygon_map, *grid,
        request.station_2_occupied ? &mask.data : nullptr)) {
      return invalid(KeepoutMaskIssue::kInvalidStation2Polygon,
        "station 2 keepout polygon is invalid or outside the active map");
    }
    if (!rasterize(request.station_3_polygon_map, *grid,
        request.station_3_occupied ? &mask.data : nullptr)) {
      return invalid(KeepoutMaskIssue::kInvalidStation3Polygon,
        "station 3 keepout polygon is invalid or outside the active map");
    }
    KeepoutMaskResult output;
    output.mask = std::move(mask);
    output.issue = KeepoutMaskIssue::kNone;
    output.detail = "keepout mask generated from durable station occupancy";
    return output;
  } catch (const std::bad_alloc &) {
    return invalid(KeepoutMaskIssue::kAllocationFailure, "keepout mask allocation failed");
  } catch (...) {
    return invalid(KeepoutMaskIssue::kAllocationFailure, "keepout mask construction failed");
  }
}

bool keepout_mask_applied_to_costmap(
  const nav_msgs::msg::OccupancyGrid & mask,
  const nav_msgs::msg::OccupancyGrid & reviewed_zones_mask,
  const nav2_msgs::msg::Costmap & global_costmap) noexcept
{
  try {
    const auto & expected = mask.info;
    const auto & reviewed = reviewed_zones_mask.info;
    const auto & observed = global_costmap.metadata;
    constexpr double kGeometryTolerance = 1.0e-6;
    const auto close = [](double left, double right) {
        return std::abs(left - right) <= kGeometryTolerance;
      };
    if (mask.header.frame_id.empty() ||
      global_costmap.header.frame_id != mask.header.frame_id ||
      reviewed_zones_mask.header.frame_id != mask.header.frame_id ||
      observed.size_x != expected.width || observed.size_y != expected.height ||
      reviewed.width != expected.width || reviewed.height != expected.height ||
      !close(observed.resolution, expected.resolution) ||
      !close(observed.origin.position.x, expected.origin.position.x) ||
      !close(observed.origin.position.y, expected.origin.position.y) ||
      !close(observed.origin.position.z, expected.origin.position.z) ||
      !close(observed.origin.orientation.x, expected.origin.orientation.x) ||
      !close(observed.origin.orientation.y, expected.origin.orientation.y) ||
      !close(observed.origin.orientation.z, expected.origin.orientation.z) ||
      !close(observed.origin.orientation.w, expected.origin.orientation.w) ||
      !close(reviewed.resolution, expected.resolution) ||
      !close(reviewed.origin.position.x, expected.origin.position.x) ||
      !close(reviewed.origin.position.y, expected.origin.position.y) ||
      !close(reviewed.origin.position.z, expected.origin.position.z) ||
      !close(reviewed.origin.orientation.x, expected.origin.orientation.x) ||
      !close(reviewed.origin.orientation.y, expected.origin.orientation.y) ||
      !close(reviewed.origin.orientation.z, expected.origin.orientation.z) ||
      !close(reviewed.origin.orientation.w, expected.origin.orientation.w) ||
      global_costmap.data.size() != mask.data.size() ||
      reviewed_zones_mask.data.size() != mask.data.size())
    {
      return false;
    }
    for (std::size_t index = 0U; index < mask.data.size(); ++index) {
      const auto requested = mask.data[index];
      const auto reviewed_cell = reviewed_zones_mask.data[index];
      const auto observed_cost = global_costmap.data[index];
      if ((requested != kMaskClear && requested != kMaskOccupied) ||
        (reviewed_cell != kMaskClear && reviewed_cell != kMaskOccupied)) {
        return false;
      }
      if (requested == kMaskOccupied && observed_cost != kNav2LethalObstacle) {
        return false;
      }
      // A clear filter cell does not mean free physical space: static walls,
      // C32 obstacles and unknown space are still Nav2's responsibility. Their
      // presence cannot prove an old filter remained, nor block every route.
      // Required occupied cells above must still be lethal in every new map.
    }
    return true;
  } catch (...) {
    return false;
  }
}

}  // namespace tjy_forklift_navigation
