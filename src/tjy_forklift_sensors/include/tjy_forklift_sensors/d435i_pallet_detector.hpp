#ifndef TJY_FORKLIFT_SENSORS__D435I_PALLET_DETECTOR_HPP_
#define TJY_FORKLIFT_SENSORS__D435I_PALLET_DETECTOR_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_sensors
{

struct PointXyzRgb
{
  // Metres in the configured D435i optical frame; RGB channels are unpacked.
  double x_m{};
  double y_m{};
  double z_m{};
  std::uint8_t red{};
  std::uint8_t green{};
  std::uint8_t blue{};
};

enum class PalletDetectionStatus : std::uint8_t
{
  kAccepted,
  kInputTooLarge,
  kInsufficientBluePoints,
  kInsufficientLateralBins,
  kInsufficientLateralBaseline,
  kInsufficientInlierBins,
  kInsufficientPlanePoints,
  kVisibleWidthTooSmall,
  kResidualTooLarge,
  kInvalidOutputGeometry,
};

struct PalletDetectionQuality
{
  std::size_t input_points{};
  std::size_t dominant_blue_points{};
  std::size_t sampled_lateral_bins{};
  std::size_t inlier_lateral_bins{};
  std::size_t plane_points{};
  double visible_width_m{};
  double residual_std_m{};
};

struct PalletPoseObservation
{
  // Pallet front-face centre in base_footprint (REP-103): +x vehicle front,
  // +y vehicle left. Yaw is the camera-facing plane normal about +z.
  double longitudinal_m{};
  double lateral_m{};
  double yaw_rad{};
};

struct FrameTransform3d
{
  // 从PointXyzRgb源坐标系到观测输出坐标系的完整刚体变换。平移单位为米；
  // rotation按行存储。调用者必须保留RealSense内部光学原点平移，禁止只换轴。
  std::array<double, 3> translation_m{};
  std::array<double, 9> rotation{
    1.0, 0.0, 0.0,
    0.0, 1.0, 0.0,
    0.0, 0.0, 1.0};
};

struct PalletDetectionResult
{
  PalletDetectionStatus status{PalletDetectionStatus::kInsufficientBluePoints};
  PalletPoseObservation observation;
  PalletDetectionQuality quality;

  bool accepted() const noexcept
  {
    return status == PalletDetectionStatus::kAccepted;
  }
};

// Pure geometry/color detector. It opens no camera, ROS graph, network or CAN
// resource, and it cannot infer contact, insertion or load state.
PalletDetectionResult detect_dominant_blue_pallet(
  const std::vector<PointXyzRgb> & points,
  const D435iPalletDetectorConfig & config,
  const FrameTransform3d & input_frame_in_output);

const char * pallet_detection_status_name(PalletDetectionStatus status) noexcept;

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__D435I_PALLET_DETECTOR_HPP_
