#include "tjy_forklift_localization/map_bundle.hpp"

#include <openssl/evp.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

namespace tjy_forklift_localization
{
namespace
{

[[noreturn]] void fail(const std::string & path, const std::string & message)
{
  throw std::invalid_argument(path + ": " + message);
}

template<typename T>
T required_scalar(const YAML::Node & parent, const char * key, const std::string & path)
{
  const auto node = parent[key];
  if (!node || !node.IsScalar()) {
    fail(path + "." + key, "is required and must be a scalar");
  }
  try {
    return node.as<T>();
  } catch (const YAML::Exception & error) {
    fail(path + "." + key, std::string("invalid scalar: ") + error.what());
  }
}

YAML::Node load_yaml(const std::filesystem::path & path, const std::string & label)
{
  try {
    return YAML::LoadFile(path.string());
  } catch (const YAML::Exception & error) {
    fail(label, std::string("cannot parse YAML: ") + error.what());
  }
}

bool within(const std::filesystem::path & child, const std::filesystem::path & root)
{
  auto child_it = child.begin();
  auto root_it = root.begin();
  for (; root_it != root.end(); ++root_it, ++child_it) {
    if (child_it == child.end() || *child_it != *root_it) {
      return false;
    }
  }
  return true;
}

std::filesystem::path resolve_existing_inside(
  const std::filesystem::path & root, const std::filesystem::path & candidate,
  const std::string & label)
{
  if (candidate.empty()) {
    fail(label, "path must not be empty");
  }
  const auto joined = candidate.is_absolute() ? candidate : root / candidate;
  std::error_code error;
  const auto canonical = std::filesystem::canonical(joined, error);
  if (error) {
    fail(label, "cannot resolve existing path: " + error.message());
  }
  if (!within(canonical, root)) {
    fail(label, "must remain inside the V2 workspace");
  }
  if (!std::filesystem::is_regular_file(canonical, error) || error) {
    fail(label, "must be a regular file");
  }
  return canonical;
}

std::string sha256(const std::filesystem::path & path)
{
  std::ifstream stream(path, std::ios::binary);
  if (!stream) {
    fail(path.string(), "cannot open for hashing");
  }

  using Context = std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)>;
  Context context(EVP_MD_CTX_new(), EVP_MD_CTX_free);
  if (!context || EVP_DigestInit_ex(context.get(), EVP_sha256(), nullptr) != 1) {
    fail(path.string(), "cannot initialize SHA-256");
  }
  std::array<char, 64U * 1024U> buffer{};
  while (stream) {
    stream.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
    const auto count = stream.gcount();
    if (count > 0 && EVP_DigestUpdate(
        context.get(), buffer.data(), static_cast<std::size_t>(count)) != 1)
    {
      fail(path.string(), "SHA-256 update failed");
    }
  }
  if (!stream.eof()) {
    fail(path.string(), "read failed while hashing");
  }

  std::array<unsigned char, EVP_MAX_MD_SIZE> digest{};
  unsigned int length = 0U;
  if (EVP_DigestFinal_ex(context.get(), digest.data(), &length) != 1 || length != 32U) {
    fail(path.string(), "SHA-256 finalization failed");
  }
  std::ostringstream output;
  output << std::hex << std::setfill('0');
  for (unsigned int index = 0; index < length; ++index) {
    output << std::setw(2) << static_cast<unsigned int>(digest[index]);
  }
  return output.str();
}

void validate_hash_text(const std::string & hash, const std::string & label)
{
  if (hash.size() != 64U || !std::all_of(hash.begin(), hash.end(), [](unsigned char value) {
      return std::isdigit(value) != 0 || (value >= 'a' && value <= 'f');
    }))
  {
    fail(label, "must be a lowercase SHA-256 digest");
  }
}

std::array<double, 3> origin(const YAML::Node & node, const std::string & label)
{
  if (!node || !node.IsSequence() || node.size() != 3U) {
    fail(label, "must contain three values");
  }
  std::array<double, 3> values{};
  for (std::size_t index = 0; index < values.size(); ++index) {
    try {
      values[index] = node[index].as<double>();
    } catch (const YAML::Exception & error) {
      fail(label, error.what());
    }
    if (!std::isfinite(values[index])) {
      fail(label, "must contain finite values");
    }
  }
  return values;
}

std::array<std::size_t, 2> dimensions(const YAML::Node & node, const std::string & label)
{
  if (!node || !node.IsSequence() || node.size() != 2U) {
    fail(label, "must contain width and height");
  }
  std::array<std::size_t, 2> values{};
  for (std::size_t index = 0; index < values.size(); ++index) {
    long long value = 0;
    try {
      value = node[index].as<long long>();
    } catch (const YAML::Exception & error) {
      fail(label, error.what());
    }
    if (value <= 0) {
      fail(label, "dimensions must be positive");
    }
    values[index] = static_cast<std::size_t>(value);
  }
  return values;
}

std::string pgm_token(std::istream & stream, const std::string & label)
{
  while (stream) {
    stream >> std::ws;
    if (stream.peek() != '#') {
      break;
    }
    std::string ignored;
    std::getline(stream, ignored);
  }
  std::string value;
  stream >> value;
  if (value.empty()) {
    fail(label, "truncated PGM header");
  }
  return value;
}

std::array<std::size_t, 2> pgm_dimensions(
  const std::filesystem::path & path, const std::string & label)
{
  std::ifstream stream(path, std::ios::binary);
  if (!stream) {
    fail(label, "cannot open PGM image");
  }
  if (pgm_token(stream, label) != "P5") {
    fail(label, "navigation image must be binary PGM (P5)");
  }
  try {
    const auto width = std::stoull(pgm_token(stream, label));
    const auto height = std::stoull(pgm_token(stream, label));
    const auto maximum = std::stoull(pgm_token(stream, label));
    if (width == 0U || height == 0U || maximum != 255U) {
      fail(label, "invalid dimensions or pixel maximum");
    }
    return {static_cast<std::size_t>(width), static_cast<std::size_t>(height)};
  } catch (const std::exception &) {
    fail(label, "invalid numeric PGM header");
  }
}

void require_equal_double(double left, double right, const std::string & label)
{
  // YAML decimal round trips can introduce insignificant representation error.
  if (!std::isfinite(left) || std::abs(left - right) > 1.0e-12) {
    fail(label, "does not match active map manifest");
  }
}

}  // namespace

MapBundle load_and_validate_map_bundle(
  const std::filesystem::path & workspace_root,
  const std::filesystem::path & mission_config_path)
{
  std::error_code error;
  const auto root = std::filesystem::canonical(workspace_root, error);
  if (error || !std::filesystem::is_directory(root)) {
    fail("workspace_root", "must resolve to an existing directory");
  }
  const auto mission_path = resolve_existing_inside(root, mission_config_path, "mission");
  const auto mission = load_yaml(mission_path, "mission");
  if (required_scalar<int>(mission, "schema_version", "mission") != 1) {
    fail("mission.schema_version", "unsupported schema version");
  }
  MapBundle result;
  result.frame_id = required_scalar<std::string>(mission, "frame_id", "mission");
  if (result.frame_id.empty() || result.frame_id.front() == '/') {
    fail("mission.frame_id", "must be a relative ROS frame identifier");
  }
  const auto maps = mission["maps"];
  if (!maps || !maps.IsMap()) {
    fail("mission.maps", "is required and must be a mapping");
  }
  result.manifest_path = resolve_existing_inside(
    root, required_scalar<std::string>(maps, "manifest", "mission.maps"),
    "mission.maps.manifest");
  const auto mission_state = resolve_existing_inside(
    root, required_scalar<std::string>(maps, "localization_state", "mission.maps"),
    "mission.maps.localization_state");
  const auto mission_navigation = resolve_existing_inside(
    root, required_scalar<std::string>(maps, "navigation_yaml", "mission.maps"),
    "mission.maps.navigation_yaml");

  const auto manifest = load_yaml(result.manifest_path, "manifest");
  if (required_scalar<int>(manifest, "schema_version", "manifest") != 1) {
    fail("manifest.schema_version", "unsupported schema version");
  }
  const auto status = required_scalar<std::string>(manifest, "status", "manifest");
  if (status.rfind("active_", 0U) != 0U) {
    fail("manifest.status", "must identify an active map bundle");
  }

  const auto bundle_directory = result.manifest_path.parent_path();
  const auto state = manifest["localization_state"];
  const auto navigation = manifest["navigation_yaml"];
  const auto image = manifest["navigation_image"];
  if (!state.IsMap() || !navigation.IsMap() || !image.IsMap()) {
    fail("manifest", "map artifact entries must be mappings");
  }
  result.localization_state_path = resolve_existing_inside(
    root, bundle_directory / required_scalar<std::string>(state, "file", "manifest.localization_state"),
    "manifest.localization_state.file");
  result.navigation_yaml_path = resolve_existing_inside(
    root, bundle_directory / required_scalar<std::string>(navigation, "file", "manifest.navigation_yaml"),
    "manifest.navigation_yaml.file");
  result.navigation_image_path = resolve_existing_inside(
    root, bundle_directory / required_scalar<std::string>(image, "file", "manifest.navigation_image"),
    "manifest.navigation_image.file");

  if (result.localization_state_path != mission_state) {
    fail("mission.maps.localization_state", "does not select the manifest localization state");
  }
  if (result.navigation_yaml_path != mission_navigation) {
    fail("mission.maps.navigation_yaml", "does not select the manifest navigation YAML");
  }

  result.localization_state_sha256 = required_scalar<std::string>(
    state, "sha256", "manifest.localization_state");
  result.navigation_yaml_sha256 = required_scalar<std::string>(
    navigation, "sha256", "manifest.navigation_yaml");
  result.navigation_image_sha256 = required_scalar<std::string>(
    image, "sha256", "manifest.navigation_image");
  validate_hash_text(result.localization_state_sha256, "manifest.localization_state.sha256");
  validate_hash_text(result.navigation_yaml_sha256, "manifest.navigation_yaml.sha256");
  validate_hash_text(result.navigation_image_sha256, "manifest.navigation_image.sha256");
  if (sha256(result.localization_state_path) != result.localization_state_sha256) {
    fail("manifest.localization_state.sha256", "content digest mismatch");
  }
  if (sha256(result.navigation_yaml_path) != result.navigation_yaml_sha256) {
    fail("manifest.navigation_yaml.sha256", "content digest mismatch");
  }
  if (sha256(result.navigation_image_path) != result.navigation_image_sha256) {
    fail("manifest.navigation_image.sha256", "content digest mismatch");
  }

  result.resolution_m = required_scalar<double>(image, "resolution_m", "manifest.navigation_image");
  if (!std::isfinite(result.resolution_m) || result.resolution_m <= 0.0) {
    fail("manifest.navigation_image.resolution_m", "must be finite and positive");
  }
  result.origin = origin(image["origin"], "manifest.navigation_image.origin");
  result.dimensions_cells = dimensions(
    image["dimensions_cells"], "manifest.navigation_image.dimensions_cells");

  const auto nav = load_yaml(result.navigation_yaml_path, "navigation_yaml");
  const auto nav_image_path = resolve_existing_inside(
    root, result.navigation_yaml_path.parent_path() /
    required_scalar<std::string>(nav, "image", "navigation_yaml"),
    "navigation_yaml.image");
  if (nav_image_path != result.navigation_image_path) {
    fail("navigation_yaml.image", "does not select the manifest navigation image");
  }
  require_equal_double(
    required_scalar<double>(nav, "resolution", "navigation_yaml"), result.resolution_m,
    "navigation_yaml.resolution");
  const auto nav_origin = origin(nav["origin"], "navigation_yaml.origin");
  for (std::size_t index = 0; index < nav_origin.size(); ++index) {
    require_equal_double(nav_origin[index], result.origin[index], "navigation_yaml.origin");
  }
  if (pgm_dimensions(result.navigation_image_path, "navigation_image") != result.dimensions_cells) {
    fail("manifest.navigation_image.dimensions_cells", "does not match PGM header");
  }
  return result;
}

}  // namespace tjy_forklift_localization
