#ifndef TJY_FORKLIFT_SENSORS__SCAN_GROUND_FILTER_HPP_
#define TJY_FORKLIFT_SENSORS__SCAN_GROUND_FILTER_HPP_

#include <array>
#include <optional>
#include <vector>

#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_sensors
{

using GroundPoint = std::array<double, 3>;

struct ScanGroundPlane
{
  // Base-frame ground model z = slope_x*x + slope_y*y + offset_m.
  double slope_x{};
  double slope_y{};
  double offset_m{};
};

double scan_ground_residual(const GroundPoint & point, const ScanGroundPlane & plane) noexcept;

// Bounded RANSAC followed by least squares. The accepted model needs broad
// spatial support and a near-ground offset. Uncertain evidence returns nullopt.
std::optional<ScanGroundPlane> fit_scan_ground_plane(
  std::vector<GroundPoint> candidates, const ScanGroundFilterConfig & config);

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__SCAN_GROUND_FILTER_HPP_
