#ifndef TJY_FORKLIFT_LOCALIZATION__MAP_BUNDLE_HPP_
#define TJY_FORKLIFT_LOCALIZATION__MAP_BUNDLE_HPP_

#include <array>
#include <cstddef>
#include <filesystem>
#include <string>

namespace tjy_forklift_localization
{

struct MapBundle
{
  std::string frame_id;
  std::filesystem::path manifest_path;
  std::filesystem::path localization_state_path;
  std::filesystem::path navigation_yaml_path;
  std::filesystem::path navigation_image_path;
  std::string localization_state_sha256;
  std::string navigation_yaml_sha256;
  std::string navigation_image_sha256;
  double resolution_m{};
  std::array<double, 3> origin{};
  std::array<std::size_t, 2> dimensions_cells{};
};

// Resolves all mission and manifest paths inside workspace_root, then verifies
// the complete frozen-map bundle without opening ROS, sensors, or network I/O.
// Any mismatch is fail-closed via std::invalid_argument.
MapBundle load_and_validate_map_bundle(
  const std::filesystem::path & workspace_root,
  const std::filesystem::path & mission_config_path);

}  // namespace tjy_forklift_localization

#endif  // TJY_FORKLIFT_LOCALIZATION__MAP_BUNDLE_HPP_
