#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

#include "tjy_forklift_sensors/d435i_pallet_detector.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace sensors = tjy_forklift_sensors;

namespace
{

sensors::SensorConfiguration configuration()
{
  return sensors::parse_sensor_configuration_file(TJY_SENSOR_CONFIG_PATH);
}

std::vector<sensors::PointXyzRgb> blue_plane(
  double slope, double intercept, std::size_t count = 5000U)
{
  std::mt19937 generator(12U);
  std::uniform_real_distribution<double> x_distribution(-0.60, 0.60);
  std::uniform_real_distribution<double> y_distribution(-0.02, 0.12);
  std::normal_distribution<double> noise(0.0, 0.005);
  std::vector<sensors::PointXyzRgb> points;
  points.reserve(count);
  for (std::size_t index = 0U; index < count; ++index) {
    const double x = x_distribution(generator);
    points.push_back({x, y_distribution(generator), intercept + slope * x + noise(generator),
      25U, 100U, 190U});
  }
  return points;
}

sensors::FrameTransform3d optical_in_base(
  const sensors::SensorConfiguration & config, double optical_offset_link_x_m = 0.0)
{
  const auto & rpy = config.d435i.extrinsic.rpy_rad;
  const double cr = std::cos(rpy[0]);
  const double sr = std::sin(rpy[0]);
  const double cp = std::cos(rpy[1]);
  const double sp = std::sin(rpy[1]);
  const double cy = std::cos(rpy[2]);
  const double sy = std::sin(rpy[2]);
  const std::array<double, 9> base_from_link{
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
    -sp, cp * sr, cp * cr};
  // REP-103 optical(+x right,+y down,+z forward) -> link(+x forward,+y left,+z up).
  const std::array<double, 9> link_from_optical{
    0.0, 0.0, 1.0,
    -1.0, 0.0, 0.0,
    0.0, -1.0, 0.0};
  sensors::FrameTransform3d output;
  for (std::size_t row = 0U; row < 3U; ++row) {
    for (std::size_t column = 0U; column < 3U; ++column) {
      output.rotation[row * 3U + column] = 0.0;
      for (std::size_t inner = 0U; inner < 3U; ++inner) {
        output.rotation[row * 3U + column] +=
          base_from_link[row * 3U + inner] * link_from_optical[inner * 3U + column];
      }
    }
  }
  output.translation_m = config.d435i.extrinsic.xyz_m;
  for (std::size_t row = 0U; row < 3U; ++row) {
    output.translation_m[row] += base_from_link[row * 3U] * optical_offset_link_x_m;
  }
  return output;
}

}  // namespace

TEST(D435iPalletDetector, DetectsSlantedDominantBlueFaceInBaseFootprint)
{
  const auto config = configuration();
  auto points = blue_plane(0.08, 1.35);
  for (std::size_t index = 0U; index < 500U; ++index) {
    points.push_back({0.0, 0.0, 2.0, 120U, 120U, 120U});
  }

  const auto result = sensors::detect_dominant_blue_pallet(
    points, config.d435i.pallet_detector, optical_in_base(config, 0.0042));

  ASSERT_TRUE(result.accepted());
  EXPECT_GT(result.quality.plane_points, 4000U);
  EXPECT_GT(result.quality.visible_width_m, 1.10);
  EXPECT_LT(result.quality.residual_std_m, 0.02);
  // Camera forward points toward vehicle -x; the observed face therefore lies
  // behind the camera in base_footprint and its normal points toward +x.
  EXPECT_LT(result.observation.longitudinal_m, config.d435i.extrinsic.xyz_m[0]);
  EXPECT_NEAR(result.observation.lateral_m, 0.0, 0.06);
  EXPECT_NEAR(result.observation.yaw_rad, 0.08, 0.07);
}

TEST(D435iPalletDetector, RejectsNonBlueAndNonFiniteSceneWithoutInventingPose)
{
  const auto config = configuration();
  std::vector<sensors::PointXyzRgb> points(
    400U, sensors::PointXyzRgb{0.0, 0.0, 1.0, 120U, 120U, 120U});
  points.push_back({std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0,
    0U, 0U, 255U});

  const auto result = sensors::detect_dominant_blue_pallet(
    points, config.d435i.pallet_detector, optical_in_base(config));

  EXPECT_EQ(result.status, sensors::PalletDetectionStatus::kInsufficientBluePoints);
  EXPECT_FALSE(result.accepted());
}

TEST(D435iPalletDetector, RejectsPartialPalletWidth)
{
  auto config = configuration();
  auto points = blue_plane(0.0, 1.5, 4000U);
  points.erase(
    std::remove_if(points.begin(), points.end(), [](const auto & point) {
      return point.x_m > 0.20;
    }),
    points.end());

  const auto result = sensors::detect_dominant_blue_pallet(
    points, config.d435i.pallet_detector, optical_in_base(config));

  EXPECT_EQ(result.status, sensors::PalletDetectionStatus::kVisibleWidthTooSmall);
}

TEST(D435iPalletDetector, NearbyBlueClutterDoesNotReplacePalletFace)
{
  const auto config = configuration();
  auto points = blue_plane(0.12, 1.50);
  std::mt19937 generator(26U);
  std::uniform_real_distribution<double> x_distribution(0.02, 0.20);
  std::uniform_real_distribution<double> y_distribution(0.10, 0.15);
  std::uniform_real_distribution<double> z_distribution(0.25, 0.40);
  for (std::size_t index = 0U; index < 3000U; ++index) {
    points.push_back({x_distribution(generator), y_distribution(generator),
      z_distribution(generator), 25U, 100U, 190U});
  }

  const auto result = sensors::detect_dominant_blue_pallet(
    points, config.d435i.pallet_detector, optical_in_base(config));

  ASSERT_TRUE(result.accepted());
  EXPECT_GT(result.quality.visible_width_m, 1.10);
  EXPECT_NEAR(result.observation.lateral_m, 0.0, 0.06);
}

TEST(D435iPalletDetector, RejectsInputBeyondConfiguredBound)
{
  auto config = configuration();
  config.d435i.pallet_detector.maximum_input_points =
    config.d435i.pallet_detector.minimum_points;
  const auto result = sensors::detect_dominant_blue_pallet(
    blue_plane(
      0.0, 1.0,
      config.d435i.pallet_detector.maximum_input_points + 1U),
    config.d435i.pallet_detector,
    optical_in_base(config));
  EXPECT_EQ(result.status, sensors::PalletDetectionStatus::kInputTooLarge);
}

TEST(D435iPalletDetector, FullOpticalTranslationChangesReportedFaceWithoutChangingYaw)
{
  const auto config = configuration();
  const auto points = blue_plane(0.04, 1.20);
  const auto without_internal_offset = sensors::detect_dominant_blue_pallet(
    points, config.d435i.pallet_detector, optical_in_base(config));
  const auto with_internal_offset = sensors::detect_dominant_blue_pallet(
    points, config.d435i.pallet_detector, optical_in_base(config, 0.0042));

  ASSERT_TRUE(without_internal_offset.accepted());
  ASSERT_TRUE(with_internal_offset.accepted());
  // 相机朝车尾，link +x方向的4.2 mm内部平移在base x上约为-4.2 mm。
  EXPECT_NEAR(
    with_internal_offset.observation.longitudinal_m -
    without_internal_offset.observation.longitudinal_m,
    -0.0042, 2.0e-5);
  EXPECT_NEAR(
    with_internal_offset.observation.yaw_rad,
    without_internal_offset.observation.yaw_rad, 1.0e-12);
}

TEST(D435iPalletDetector, RejectsNonRigidInputTransform)
{
  const auto config = configuration();
  auto transform = optical_in_base(config);
  transform.rotation[0] = 2.0;
  EXPECT_THROW(
    sensors::detect_dominant_blue_pallet(
      blue_plane(0.0, 1.0), config.d435i.pallet_detector, transform),
    std::invalid_argument);
}
