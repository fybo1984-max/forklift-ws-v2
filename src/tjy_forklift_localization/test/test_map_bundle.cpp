#include <gtest/gtest.h>

#include <filesystem>

#include "tjy_forklift_localization/map_bundle.hpp"

namespace localization = tjy_forklift_localization;

TEST(MapBundle, ValidatesAuthoritativeActiveBundle)
{
  const auto bundle = localization::load_and_validate_map_bundle(
    TJY_WORKSPACE_ROOT, TJY_MISSION_CONFIG_PATH);

  EXPECT_EQ(bundle.frame_id, "map");
  EXPECT_EQ(bundle.localization_state_path.filename(),
    "site_mapping_2d_20260902_174638.pbstream");
  EXPECT_EQ(bundle.navigation_yaml_path.filename(),
    "site_mapping_2d_20260902_174638_nav_blocked_gap_20260904.yaml");
  EXPECT_EQ(bundle.navigation_image_path.filename(),
    "site_mapping_2d_20260902_174638_nav_blocked_gap_20260904.pgm");
  EXPECT_DOUBLE_EQ(bundle.resolution_m, 0.05);
  EXPECT_EQ(bundle.dimensions_cells[0], 732U);
  EXPECT_EQ(bundle.dimensions_cells[1], 443U);
}

TEST(MapBundle, RejectsMissionOutsideWorkspace)
{
  EXPECT_THROW(
    localization::load_and_validate_map_bundle(TJY_WORKSPACE_ROOT, "/etc/hosts"),
    std::invalid_argument);
}
