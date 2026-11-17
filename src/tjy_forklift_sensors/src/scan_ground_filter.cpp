#include "tjy_forklift_sensors/scan_ground_filter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

namespace tjy_forklift_sensors
{
namespace
{

bool bounded_plane(const ScanGroundPlane & plane, const ScanGroundFilterConfig & config)
{
  constexpr double pi = 3.14159265358979323846;
  return std::isfinite(plane.slope_x) && std::isfinite(plane.slope_y) &&
    std::isfinite(plane.offset_m) &&
    std::hypot(plane.slope_x, plane.slope_y) <= std::tan(config.max_tilt_deg * pi / 180.0) &&
    std::abs(plane.offset_m) <= config.max_offset_m;
}

bool spatial_coverage(const std::vector<GroundPoint> & points, double minimum_span_m)
{
  if (points.empty()) {return false;}
  double mean_x = 0.0;
  double mean_y = 0.0;
  for (const auto & point : points) {
    mean_x += point[0];
    mean_y += point[1];
  }
  mean_x /= points.size();
  mean_y /= points.size();
  double xx = 0.0;
  double xy = 0.0;
  double yy = 0.0;
  for (const auto & point : points) {
    const double x = point[0] - mean_x;
    const double y = point[1] - mean_y;
    xx += x * x;
    xy += x * y;
    yy += y * y;
  }
  // Ground visible beside a wall need not surround the vehicle. Require broad
  // support on both PCA axes, which also rejects a narrow diagonal stripe that
  // would pass axis-aligned XY extents and yield an unstable plane.
  const double angle = 0.5 * std::atan2(2.0 * xy, xx - yy);
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  double minimum_major = std::numeric_limits<double>::infinity();
  double minimum_minor = minimum_major;
  double maximum_major = -minimum_major;
  double maximum_minor = maximum_major;
  for (const auto & point : points) {
    const double x = point[0] - mean_x;
    const double y = point[1] - mean_y;
    const double major = c * x + s * y;
    const double minor = -s * x + c * y;
    minimum_major = std::min(minimum_major, major);
    maximum_major = std::max(maximum_major, major);
    minimum_minor = std::min(minimum_minor, minor);
    maximum_minor = std::max(maximum_minor, minor);
  }
  return maximum_major - minimum_major >= minimum_span_m &&
    maximum_minor - minimum_minor >= minimum_span_m;
}

std::optional<ScanGroundPlane> plane_from_three(
  const GroundPoint & first, const GroundPoint & second, const GroundPoint & third)
{
  const GroundPoint u{second[0] - first[0], second[1] - first[1], second[2] - first[2]};
  const GroundPoint v{third[0] - first[0], third[1] - first[1], third[2] - first[2]};
  const double normal_x = u[1] * v[2] - u[2] * v[1];
  const double normal_y = u[2] * v[0] - u[0] * v[2];
  const double normal_z = u[0] * v[1] - u[1] * v[0];
  if (std::abs(normal_z) <= 1.0e-12) {return std::nullopt;}
  ScanGroundPlane plane{-normal_x / normal_z, -normal_y / normal_z, 0.0};
  plane.offset_m = first[2] - plane.slope_x * first[0] - plane.slope_y * first[1];
  return plane;
}

std::optional<ScanGroundPlane> least_squares_plane(const std::vector<GroundPoint> & points)
{
  GroundPoint mean{};
  for (const auto & point : points) {
    for (std::size_t axis = 0; axis < mean.size(); ++axis) {mean[axis] += point[axis];}
  }
  for (auto & coordinate : mean) {coordinate /= static_cast<double>(points.size());}
  double xx = 0.0, yy = 0.0, xy = 0.0, xz = 0.0, yz = 0.0;
  for (const auto & point : points) {
    const double x = point[0] - mean[0];
    const double y = point[1] - mean[1];
    const double z = point[2] - mean[2];
    xx += x * x;
    yy += y * y;
    xy += x * y;
    xz += x * z;
    yz += y * z;
  }
  // Centering reduces the normal equations to a 2x2 covariance system.
  const double determinant = xx * yy - xy * xy;
  if (determinant <= 1.0e-12 * std::max(1.0, xx * yy)) {return std::nullopt;}
  ScanGroundPlane plane{
    (xz * yy - yz * xy) / determinant,
    (yz * xx - xz * xy) / determinant, 0.0};
  plane.offset_m = mean[2] - plane.slope_x * mean[0] - plane.slope_y * mean[1];
  return plane;
}

}  // namespace

double scan_ground_residual(const GroundPoint & point, const ScanGroundPlane & plane) noexcept
{
  return point[2] - plane.slope_x * point[0] - plane.slope_y * point[1] - plane.offset_m;
}

std::optional<ScanGroundPlane> fit_scan_ground_plane(
  std::vector<GroundPoint> candidates, const ScanGroundFilterConfig & config)
{
  if (config.minimum_inliers < 3U || config.sample_limit < config.minimum_inliers ||
    config.ransac_iterations == 0U || !std::isfinite(config.max_tilt_deg) ||
    config.max_tilt_deg <= 0.0 || config.max_tilt_deg >= 90.0 ||
    !std::isfinite(config.max_offset_m) || config.max_offset_m <= 0.0 ||
    !std::isfinite(config.inlier_distance_m) || config.inlier_distance_m <= 0.0 ||
    !std::isfinite(config.minimum_span_m) || config.minimum_span_m <= 0.0 ||
    !std::isfinite(config.minimum_inlier_fraction) || config.minimum_inlier_fraction <= 0.0 ||
    config.minimum_inlier_fraction > 1.0 || candidates.size() < config.minimum_inliers ||
    std::any_of(candidates.begin(), candidates.end(), [](const auto & point) {
      return !std::all_of(point.begin(), point.end(), [](double value) {
        return std::isfinite(value);
      });
    }) ||
    !spatial_coverage(candidates, config.minimum_span_m))
  {
    return std::nullopt;
  }
  // A fixed seed gives repeatable replay. Work is bounded by the configured
  // sample limit and trial count, independently of raw C32 cloud density.
  std::mt19937 random(0U);
  if (candidates.size() > config.sample_limit) {
    std::shuffle(candidates.begin(), candidates.end(), random);
    candidates.resize(config.sample_limit);
  }
  std::uniform_int_distribution<std::size_t> pick(0U, candidates.size() - 1U);
  std::optional<ScanGroundPlane> best;
  std::size_t best_count = 0U;
  for (std::uint32_t trial = 0; trial < config.ransac_iterations; ++trial) {
    const auto plane = plane_from_three(
      candidates[pick(random)], candidates[pick(random)], candidates[pick(random)]);
    if (!plane || !bounded_plane(*plane, config)) {continue;}
    const auto count = static_cast<std::size_t>(std::count_if(
      candidates.begin(), candidates.end(), [&plane, &config](const auto & point) {
        return std::abs(scan_ground_residual(point, *plane)) < config.inlier_distance_m;
      }));
    if (count > best_count) {best_count = count; best = plane;}
  }
  if (!best || best_count < config.minimum_inliers ||
    static_cast<double>(best_count) < config.minimum_inlier_fraction * candidates.size())
  {
    return std::nullopt;
  }
  std::vector<GroundPoint> inliers;
  inliers.reserve(best_count);
  for (const auto & point : candidates) {
    if (std::abs(scan_ground_residual(point, *best)) < config.inlier_distance_m) {
      inliers.push_back(point);
    }
  }
  if (!spatial_coverage(inliers, config.minimum_span_m)) {return std::nullopt;}
  const auto refined = least_squares_plane(inliers);
  return refined && bounded_plane(*refined, config) ? refined : std::nullopt;
}

}  // namespace tjy_forklift_sensors
