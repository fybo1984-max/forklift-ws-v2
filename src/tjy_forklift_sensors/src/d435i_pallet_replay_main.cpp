#include <exception>
#include <iomanip>
#include <iostream>
#include <string>

#include "tjy_forklift_sensors/d435i_pallet_detector.hpp"
#include "tjy_forklift_sensors/d435i_tf_adapter.hpp"
#include "tjy_forklift_sensors/npy_xyzrgb_reader.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace
{

double parse_number(const char * text)
{
  std::size_t consumed = 0U;
  const std::string input{text};
  const double value = std::stod(input, &consumed);
  if (consumed != input.size()) {
    throw std::invalid_argument("TF argument contains trailing characters");
  }
  return value;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 9) {
    std::cerr <<
      "usage: tjy_d435i_pallet_replay /path/to/sensors.yaml "
      "tx ty tz qx qy qz qw < points_rgb.npy\n";
    return 1;
  }
  try {
    const auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(argv[1]);
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = sensors.d435i.pallet_detector.output_frame_id;
    transform.child_frame_id = sensors.d435i.pallet_detector.input_frame_id;
    transform.transform.translation.x = parse_number(argv[2]);
    transform.transform.translation.y = parse_number(argv[3]);
    transform.transform.translation.z = parse_number(argv[4]);
    transform.transform.rotation.x = parse_number(argv[5]);
    transform.transform.rotation.y = parse_number(argv[6]);
    transform.transform.rotation.z = parse_number(argv[7]);
    transform.transform.rotation.w = parse_number(argv[8]);
    const auto points = tjy_forklift_sensors::read_npy_xyzrgb(
      std::cin, sensors.d435i.pallet_detector.maximum_input_points);
    const auto result = tjy_forklift_sensors::detect_dominant_blue_pallet(
      points, sensors.d435i.pallet_detector,
      tjy_forklift_sensors::make_d435i_frame_transform(
        transform, sensors.d435i.pallet_detector.output_frame_id,
        sensors.d435i.pallet_detector.input_frame_id));
    std::cout << std::setprecision(12)
              << "{\"status\":\""
              << tjy_forklift_sensors::pallet_detection_status_name(result.status)
              << "\",\"accepted\":" << (result.accepted() ? "true" : "false")
              << ",\"longitudinal_m\":" << result.observation.longitudinal_m
              << ",\"lateral_m\":" << result.observation.lateral_m
              << ",\"yaw_rad\":" << result.observation.yaw_rad
              << ",\"quality\":{\"input_points\":" << result.quality.input_points
              << ",\"dominant_blue_points\":" << result.quality.dominant_blue_points
              << ",\"sampled_lateral_bins\":" << result.quality.sampled_lateral_bins
              << ",\"inlier_lateral_bins\":" << result.quality.inlier_lateral_bins
              << ",\"plane_points\":" << result.quality.plane_points
              << ",\"visible_width_m\":" << result.quality.visible_width_m
              << ",\"residual_std_m\":" << result.quality.residual_std_m
              << "}}\n";
    return result.accepted() ? 0 : 2;
  } catch (const std::exception & error) {
    std::cerr << "D435i pallet replay rejected: " << error.what() << '\n';
    return 1;
  }
}
