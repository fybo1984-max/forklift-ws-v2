#include "tjy_forklift_sensors/d435i_pallet_detector.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace tjy_forklift_sensors
{
namespace
{

struct OpticalPoint
{
  double x{};
  double y{};
  double z{};
};

double quantile(std::vector<double> values, double fraction)
{
  if (values.empty()) {
    throw std::invalid_argument("cannot calculate a quantile of an empty set");
  }
  std::sort(values.begin(), values.end());
  const double position = fraction * static_cast<double>(values.size() - 1U);
  const auto lower = static_cast<std::size_t>(std::floor(position));
  const auto upper = static_cast<std::size_t>(std::ceil(position));
  const double weight = position - static_cast<double>(lower);
  return values[lower] * (1.0 - weight) + values[upper] * weight;
}

double median(std::vector<double> values)
{
  return quantile(std::move(values), 0.5);
}

std::pair<double, double> linear_fit(
  const std::vector<double> & x, const std::vector<double> & z)
{
  if (x.size() != z.size() || x.size() < 2U) {
    throw std::invalid_argument("linear fit requires two equally sized samples");
  }
  double sum_x = 0.0;
  double sum_z = 0.0;
  double sum_xx = 0.0;
  double sum_xz = 0.0;
  for (std::size_t index = 0U; index < x.size(); ++index) {
    sum_x += x[index];
    sum_z += z[index];
    sum_xx += x[index] * x[index];
    sum_xz += x[index] * z[index];
  }
  const double count = static_cast<double>(x.size());
  const double denominator = count * sum_xx - sum_x * sum_x;
  if (!std::isfinite(denominator) || std::abs(denominator) <=
    std::numeric_limits<double>::epsilon())
  {
    throw std::invalid_argument("linear fit has no lateral baseline");
  }
  const double slope = (count * sum_xz - sum_x * sum_z) / denominator;
  const double intercept = (sum_z - slope * sum_x) / count;
  return {slope, intercept};
}

std::array<double, 3> rotate(
  const std::array<double, 3> & vector, const std::array<double, 9> & matrix)
{
  return {
    matrix[0] * vector[0] + matrix[1] * vector[1] + matrix[2] * vector[2],
    matrix[3] * vector[0] + matrix[4] * vector[1] + matrix[5] * vector[2],
    matrix[6] * vector[0] + matrix[7] * vector[1] + matrix[8] * vector[2]};
}

bool valid_rigid_transform(const FrameTransform3d & transform) noexcept
{
  const auto finite = [](double value) {return std::isfinite(value);};
  if (!std::all_of(
      transform.translation_m.begin(), transform.translation_m.end(), finite) ||
    !std::all_of(transform.rotation.begin(), transform.rotation.end(), finite))
  {
    return false;
  }
  const auto row_dot = [&transform](std::size_t left, std::size_t right) {
      return transform.rotation[left * 3U] * transform.rotation[right * 3U] +
             transform.rotation[left * 3U + 1U] * transform.rotation[right * 3U + 1U] +
             transform.rotation[left * 3U + 2U] * transform.rotation[right * 3U + 2U];
    };
  constexpr double tolerance = 1.0e-6;
  if (std::abs(row_dot(0U, 0U) - 1.0) > tolerance ||
    std::abs(row_dot(1U, 1U) - 1.0) > tolerance ||
    std::abs(row_dot(2U, 2U) - 1.0) > tolerance ||
    std::abs(row_dot(0U, 1U)) > tolerance ||
    std::abs(row_dot(0U, 2U)) > tolerance ||
    std::abs(row_dot(1U, 2U)) > tolerance)
  {
    return false;
  }
  const double determinant =
    transform.rotation[0] *
    (transform.rotation[4] * transform.rotation[8] -
    transform.rotation[5] * transform.rotation[7]) -
    transform.rotation[1] *
    (transform.rotation[3] * transform.rotation[8] -
    transform.rotation[5] * transform.rotation[6]) +
    transform.rotation[2] *
    (transform.rotation[3] * transform.rotation[7] -
    transform.rotation[4] * transform.rotation[6]);
  return std::abs(determinant - 1.0) <= tolerance;
}

void validate_config(
  const D435iPalletDetectorConfig & config, const FrameTransform3d & transform)
{
  const std::array<double, 14> values{
    config.minimum_depth_m, config.maximum_depth_m, config.maximum_abs_lateral_m,
    config.minimum_vertical_m, config.maximum_vertical_m, config.blue_to_red_ratio,
    config.blue_to_green_ratio, config.lateral_bin_m,
    config.nearest_surface_quantile, config.minimum_expected_fraction_per_bin,
    config.minimum_pair_baseline_m, config.plane_inlier_band_m,
    config.minimum_visible_width_m, config.maximum_residual_std_m};
  const bool finite = std::all_of(values.begin(), values.end(), [](double value) {
    return std::isfinite(value);
  }) && valid_rigid_transform(transform);
  if (!finite || config.input_frame_id.empty() || config.output_frame_id.empty() ||
    config.minimum_depth_m <= 0.0 || config.minimum_depth_m >= config.maximum_depth_m ||
    config.maximum_abs_lateral_m <= 0.0 ||
    config.minimum_vertical_m >= config.maximum_vertical_m ||
    config.blue_to_red_ratio < 1.0 || config.blue_to_green_ratio < 1.0 ||
    config.lateral_bin_m <= 0.0 || config.nearest_surface_quantile <= 0.0 ||
    config.nearest_surface_quantile >= 0.5 || config.minimum_points_per_bin == 0U ||
    config.minimum_expected_fraction_per_bin <= 0.0 ||
    config.minimum_expected_fraction_per_bin > 1.0 || config.minimum_lateral_bins < 3U ||
    config.minimum_pair_baseline_m <= 0.0 || config.plane_inlier_band_m <= 0.0 ||
    config.edge_lower_quantile < 0.0 ||
    config.edge_lower_quantile >= config.edge_upper_quantile ||
    config.edge_upper_quantile > 1.0 || config.minimum_points < 3U ||
    config.maximum_input_points < config.minimum_points ||
    config.minimum_visible_width_m <= 0.0 ||
    config.minimum_pair_baseline_m >= config.minimum_visible_width_m ||
    config.maximum_residual_std_m <= 0.0)
  {
    throw std::invalid_argument("invalid D435i pallet detector configuration");
  }
}

}  // namespace

PalletDetectionResult detect_dominant_blue_pallet(
  const std::vector<PointXyzRgb> & points,
  const D435iPalletDetectorConfig & config,
  const FrameTransform3d & input_frame_in_output)
{
  validate_config(config, input_frame_in_output);
  PalletDetectionResult output;
  output.quality.input_points = points.size();
  if (points.size() > config.maximum_input_points) {
    output.status = PalletDetectionStatus::kInputTooLarge;
    return output;
  }

  std::vector<OpticalPoint> candidates;
  candidates.reserve(points.size());
  for (const auto & point : points) {
    if (!std::isfinite(point.x_m) || !std::isfinite(point.y_m) ||
      !std::isfinite(point.z_m) || point.z_m < config.minimum_depth_m ||
      point.z_m > config.maximum_depth_m ||
      std::abs(point.x_m) > config.maximum_abs_lateral_m ||
      point.y_m < config.minimum_vertical_m || point.y_m > config.maximum_vertical_m ||
      point.blue < config.minimum_blue ||
      static_cast<double>(point.blue) <
      static_cast<double>(point.red) * config.blue_to_red_ratio ||
      static_cast<double>(point.blue) <
      static_cast<double>(point.green) * config.blue_to_green_ratio)
    {
      continue;
    }
    candidates.push_back({point.x_m, point.y_m, point.z_m});
  }
  output.quality.dominant_blue_points = candidates.size();
  if (candidates.size() < config.minimum_points) {
    output.status = PalletDetectionStatus::kInsufficientBluePoints;
    return output;
  }

  const auto x_bounds = std::minmax_element(
    candidates.begin(), candidates.end(), [](const auto & left, const auto & right) {
      return left.x < right.x;
    });
  const double x_min = std::floor(x_bounds.first->x / config.lateral_bin_m) *
    config.lateral_bin_m;
  const double x_max = std::ceil(x_bounds.second->x / config.lateral_bin_m) *
    config.lateral_bin_m;
  const double span = std::max(config.lateral_bin_m, x_max - x_min);
  const auto bin_count = static_cast<std::size_t>(
    std::ceil(span / config.lateral_bin_m));
  std::vector<std::vector<double>> depth_bins(bin_count);
  for (const auto & point : candidates) {
    const auto raw_index = static_cast<std::size_t>(
      std::max(0.0, std::floor((point.x - x_min) / config.lateral_bin_m)));
    const auto index = std::min(raw_index, bin_count - 1U);
    depth_bins[index].push_back(point.z);
  }
  const double expected_per_bin = static_cast<double>(candidates.size()) *
    config.lateral_bin_m / span;
  const auto fraction_minimum = static_cast<std::size_t>(
    config.minimum_expected_fraction_per_bin * expected_per_bin);
  const auto minimum_per_bin = std::max<std::size_t>(
    config.minimum_points_per_bin, fraction_minimum);
  std::vector<double> sample_x;
  std::vector<double> sample_z;
  for (std::size_t index = 0U; index < depth_bins.size(); ++index) {
    if (depth_bins[index].size() < minimum_per_bin) {
      continue;
    }
    sample_x.push_back(
      x_min + (static_cast<double>(index) + 0.5) * config.lateral_bin_m);
    sample_z.push_back(quantile(depth_bins[index], config.nearest_surface_quantile));
  }
  output.quality.sampled_lateral_bins = sample_x.size();
  if (sample_x.size() < config.minimum_lateral_bins) {
    output.status = PalletDetectionStatus::kInsufficientLateralBins;
    return output;
  }

  std::vector<double> pair_slopes;
  for (std::size_t right = 0U; right < sample_x.size(); ++right) {
    for (std::size_t left = 0U; left < right; ++left) {
      const double dx = sample_x[right] - sample_x[left];
      if (dx >= config.minimum_pair_baseline_m) {
        pair_slopes.push_back((sample_z[right] - sample_z[left]) / dx);
      }
    }
  }
  if (pair_slopes.empty()) {
    output.status = PalletDetectionStatus::kInsufficientLateralBaseline;
    return output;
  }
  double slope = median(std::move(pair_slopes));
  std::vector<double> intercepts;
  intercepts.reserve(sample_x.size());
  for (std::size_t index = 0U; index < sample_x.size(); ++index) {
    intercepts.push_back(sample_z[index] - slope * sample_x[index]);
  }
  double intercept = median(std::move(intercepts));
  std::vector<double> residuals;
  residuals.reserve(sample_x.size());
  for (std::size_t index = 0U; index < sample_x.size(); ++index) {
    residuals.push_back(sample_z[index] - (slope * sample_x[index] + intercept));
  }
  const double residual_median = median(residuals);
  std::vector<double> inlier_x;
  std::vector<double> inlier_z;
  for (std::size_t index = 0U; index < sample_x.size(); ++index) {
    if (std::abs(residuals[index] - residual_median) <= config.plane_inlier_band_m) {
      inlier_x.push_back(sample_x[index]);
      inlier_z.push_back(sample_z[index]);
    }
  }
  output.quality.inlier_lateral_bins = inlier_x.size();
  if (inlier_x.size() < config.minimum_lateral_bins) {
    output.status = PalletDetectionStatus::kInsufficientInlierBins;
    return output;
  }
  std::tie(slope, intercept) = linear_fit(inlier_x, inlier_z);

  std::vector<OpticalPoint> face;
  face.reserve(candidates.size());
  for (const auto & point : candidates) {
    if (std::abs(point.z - (slope * point.x + intercept)) <=
      config.plane_inlier_band_m)
    {
      face.push_back(point);
    }
  }
  if (face.size() < config.minimum_points) {
    output.quality.plane_points = face.size();
    output.status = PalletDetectionStatus::kInsufficientPlanePoints;
    return output;
  }
  std::vector<double> face_x;
  face_x.reserve(face.size());
  for (const auto & point : face) {
    face_x.push_back(point.x);
  }
  const double edge_low = quantile(face_x, config.edge_lower_quantile);
  const double edge_high = quantile(face_x, config.edge_upper_quantile);
  const double visible_width = edge_high - edge_low;
  output.quality.visible_width_m = visible_width;
  if (visible_width < config.minimum_visible_width_m) {
    output.status = PalletDetectionStatus::kVisibleWidthTooSmall;
    return output;
  }

  std::vector<double> final_x;
  std::vector<double> final_y;
  std::vector<double> final_z;
  for (const auto & point : face) {
    if (point.x >= edge_low && point.x <= edge_high) {
      final_x.push_back(point.x);
      final_y.push_back(point.y);
      final_z.push_back(point.z);
    }
  }
  output.quality.plane_points = final_x.size();
  if (final_x.size() < config.minimum_points) {
    output.status = PalletDetectionStatus::kInsufficientPlanePoints;
    return output;
  }
  std::tie(slope, intercept) = linear_fit(final_x, final_z);
  double squared_residual_sum = 0.0;
  for (std::size_t index = 0U; index < final_x.size(); ++index) {
    const double residual = final_z[index] - (slope * final_x[index] + intercept);
    squared_residual_sum += residual * residual;
  }
  output.quality.residual_std_m = std::sqrt(
    squared_residual_sum / static_cast<double>(final_x.size()));
  if (output.quality.residual_std_m > config.maximum_residual_std_m) {
    output.status = PalletDetectionStatus::kResidualTooLarge;
    return output;
  }

  const double center_x = 0.5 * (edge_low + edge_high);
  const double center_y = median(final_y);
  const double center_z = slope * center_x + intercept;
  const double normal_scale = std::hypot(slope, 1.0);
  const std::array<double, 3> optical_center{center_x, center_y, center_z};
  const std::array<double, 3> optical_normal{slope / normal_scale, 0.0, -1.0 / normal_scale};
  auto base_center = rotate(optical_center, input_frame_in_output.rotation);
  const auto base_normal = rotate(optical_normal, input_frame_in_output.rotation);
  for (std::size_t index = 0U; index < base_center.size(); ++index) {
    base_center[index] += input_frame_in_output.translation_m[index];
  }
  const double horizontal_normal = std::hypot(base_normal[0], base_normal[1]);
  if (!std::all_of(base_center.begin(), base_center.end(), [](double value) {
      return std::isfinite(value);
    }) || !std::isfinite(horizontal_normal) || horizontal_normal <=
    std::numeric_limits<double>::epsilon())
  {
    output.status = PalletDetectionStatus::kInvalidOutputGeometry;
    return output;
  }
  output.observation.longitudinal_m = base_center[0];
  output.observation.lateral_m = base_center[1];
  output.observation.yaw_rad = std::atan2(base_normal[1], base_normal[0]);
  output.status = PalletDetectionStatus::kAccepted;
  return output;
}

const char * pallet_detection_status_name(PalletDetectionStatus status) noexcept
{
  switch (status) {
    case PalletDetectionStatus::kAccepted: return "accepted";
    case PalletDetectionStatus::kInputTooLarge: return "input_too_large";
    case PalletDetectionStatus::kInsufficientBluePoints: return "insufficient_blue_points";
    case PalletDetectionStatus::kInsufficientLateralBins: return "insufficient_lateral_bins";
    case PalletDetectionStatus::kInsufficientLateralBaseline:
      return "insufficient_lateral_baseline";
    case PalletDetectionStatus::kInsufficientInlierBins: return "insufficient_inlier_bins";
    case PalletDetectionStatus::kInsufficientPlanePoints: return "insufficient_plane_points";
    case PalletDetectionStatus::kVisibleWidthTooSmall: return "visible_width_too_small";
    case PalletDetectionStatus::kResidualTooLarge: return "residual_too_large";
    case PalletDetectionStatus::kInvalidOutputGeometry: return "invalid_output_geometry";
    default: return "unknown";
  }
}

}  // namespace tjy_forklift_sensors
