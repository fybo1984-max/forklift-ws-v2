#include "tjy_forklift_navigation/keepout_mask_core.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <vector>

namespace navigation = tjy_forklift_navigation;

namespace
{

navigation::KeepoutMaskRequest request()
{
  navigation::KeepoutMaskRequest output;
  output.map_frame = "map";
  output.map_metadata.resolution = 1.0F;
  output.map_metadata.width = 4U;
  output.map_metadata.height = 4U;
  output.map_metadata.origin.orientation.w = 1.0;
  output.station_1_polygon_map = {
    {3.1, 0.1}, {3.9, 0.1}, {3.9, 0.9}, {3.1, 0.9}};
  output.station_2_polygon_map = {
    {0.2, 0.2}, {1.8, 0.2}, {1.8, 1.8}, {0.2, 1.8}};
  output.station_3_polygon_map = {
    {2.2, 2.2}, {3.8, 2.2}, {3.8, 3.8}, {2.2, 3.8}};
  return output;
}

std::int8_t cell(
  const nav_msgs::msg::OccupancyGrid & grid, std::uint32_t x, std::uint32_t y)
{
  return grid.data[static_cast<std::size_t>(y) * grid.info.width + x];
}

nav2_msgs::msg::Costmap applied_costmap(const nav_msgs::msg::OccupancyGrid & mask)
{
  nav2_msgs::msg::Costmap output;
  output.header.frame_id = mask.header.frame_id;
  output.metadata.resolution = mask.info.resolution;
  output.metadata.size_x = mask.info.width;
  output.metadata.size_y = mask.info.height;
  output.metadata.origin = mask.info.origin;
  output.data.reserve(mask.data.size());
  for (const auto value : mask.data) {
    output.data.push_back(value == 100 ? 254U : 0U);
  }
  return output;
}

}  // namespace

TEST(KeepoutMaskCore, OccupancyFactsSelectTheirReviewedPolygons)
{
  auto input = request();
  input.station_2_occupied = true;
  auto result = navigation::make_keepout_mask(input);
  ASSERT_TRUE(result.mask.has_value()) << result.detail;
  EXPECT_EQ(result.issue, navigation::KeepoutMaskIssue::kNone);
  EXPECT_EQ(result.mask->header.frame_id, "map");
  EXPECT_EQ(result.mask->data.size(), 16U);
  EXPECT_EQ(cell(*result.mask, 0U, 0U), 100);
  EXPECT_EQ(cell(*result.mask, 1U, 1U), 100);
  EXPECT_EQ(cell(*result.mask, 2U, 2U), 0);
  EXPECT_EQ(cell(*result.mask, 3U, 0U), 100);

  input.station_3_occupied = true;
  result = navigation::make_keepout_mask(input);
  ASSERT_TRUE(result.mask.has_value()) << result.detail;
  EXPECT_EQ(cell(*result.mask, 0U, 0U), 100);
  EXPECT_EQ(cell(*result.mask, 3U, 3U), 100);

  input.station_2_occupied = false;
  result = navigation::make_keepout_mask(input);
  ASSERT_TRUE(result.mask.has_value()) << result.detail;
  EXPECT_EQ(cell(*result.mask, 0U, 0U), 0);
  EXPECT_EQ(cell(*result.mask, 3U, 0U), 100);
  EXPECT_EQ(cell(*result.mask, 3U, 3U), 100);
}

TEST(KeepoutMaskCore, CompletedPickupReleasesOnlySourceReservationAndValidatesDormantGeometry)
{
  auto input = request();
  input.station_2_occupied = true;
  input.station_3_occupied = true;
  input.station_1_pickup_reserved = false;
  auto result = navigation::make_keepout_mask(input);
  ASSERT_TRUE(result.mask.has_value());
  EXPECT_EQ(cell(*result.mask, 3U, 0U), 0);
  EXPECT_EQ(cell(*result.mask, 0U, 0U), 100);
  EXPECT_EQ(cell(*result.mask, 3U, 3U), 100);
  input.station_1_pickup_reserved = true;
  result = navigation::make_keepout_mask(input);
  ASSERT_TRUE(result.mask.has_value());
  EXPECT_EQ(cell(*result.mask, 3U, 0U), 100);
  input.station_1_pickup_reserved = false;
  input.station_1_polygon_map = {{0.0, 0.0}};
  result = navigation::make_keepout_mask(input);
  EXPECT_FALSE(result.mask.has_value());
  EXPECT_EQ(result.issue, navigation::KeepoutMaskIssue::kInvalidStation1Polygon);
}

TEST(KeepoutMaskCore, PolygonIsTransformedThroughPlanarMapOrigin)
{
  auto input = request();
  input.map_metadata.width = 3U;
  input.map_metadata.height = 3U;
  input.map_metadata.origin.position.x = 10.0;
  input.map_metadata.origin.position.y = 20.0;
  const double half_yaw = std::acos(-1.0) / 4.0;
  input.map_metadata.origin.orientation.z = std::sin(half_yaw);
  input.map_metadata.origin.orientation.w = std::cos(half_yaw);
  // Grid-local [0.2, 1.8] x [0.2, 1.8] rotated +90 degrees into map.
  input.station_1_polygon_map = {
    {9.9, 22.1}, {9.9, 22.8}, {9.2, 22.8}, {9.2, 22.1}};
  input.station_2_polygon_map = {
    {9.8, 20.2}, {9.8, 21.8}, {8.2, 21.8}, {8.2, 20.2}};
  input.station_3_polygon_map = {
    {9.8, 22.1}, {9.8, 22.8}, {9.1, 22.8}, {9.1, 22.1}};
  input.station_2_occupied = true;

  const auto result = navigation::make_keepout_mask(input);
  ASSERT_TRUE(result.mask.has_value()) << result.detail;
  EXPECT_EQ(cell(*result.mask, 0U, 0U), 100);
  EXPECT_EQ(cell(*result.mask, 1U, 1U), 100);
  EXPECT_EQ(cell(*result.mask, 2U, 2U), 0);
}

TEST(KeepoutMaskCore, PartialCellOverlapIsConservativelyMarked)
{
  auto input = request();
  input.station_2_polygon_map = {
    {0.90, 0.90}, {1.10, 0.90}, {1.10, 1.10}, {0.90, 1.10}};
  input.station_2_occupied = true;

  const auto result = navigation::make_keepout_mask(input);
  ASSERT_TRUE(result.mask.has_value()) << result.detail;
  EXPECT_EQ(cell(*result.mask, 0U, 0U), 100);
  EXPECT_EQ(cell(*result.mask, 1U, 0U), 100);
  EXPECT_EQ(cell(*result.mask, 0U, 1U), 100);
  EXPECT_EQ(cell(*result.mask, 1U, 1U), 100);
  EXPECT_EQ(cell(*result.mask, 2U, 2U), 0);
}

TEST(KeepoutMaskCore, InvalidMetadataProducesNoPublishableMask)
{
  auto input = request();
  input.map_metadata.resolution = 0.0F;
  auto result = navigation::make_keepout_mask(input);
  EXPECT_FALSE(result.mask.has_value());
  EXPECT_EQ(result.issue, navigation::KeepoutMaskIssue::kInvalidMapMetadata);

  input = request();
  input.map_metadata.origin.orientation.x = 0.1;
  result = navigation::make_keepout_mask(input);
  EXPECT_FALSE(result.mask.has_value());
  EXPECT_EQ(result.issue, navigation::KeepoutMaskIssue::kInvalidMapMetadata);

  input = request();
  input.map_frame = "/map";
  result = navigation::make_keepout_mask(input);
  EXPECT_FALSE(result.mask.has_value());
  EXPECT_EQ(result.issue, navigation::KeepoutMaskIssue::kInvalidFrame);
}

TEST(KeepoutMaskCore, InvalidDormantPolygonStillFailsClosed)
{
  auto input = request();
  input.station_1_polygon_map = {
    {3.1, 0.1}, {3.9, 0.9}, {3.1, 0.9}, {3.9, 0.1}};
  const auto station_1_crossed = navigation::make_keepout_mask(input);
  EXPECT_FALSE(station_1_crossed.mask.has_value());
  EXPECT_EQ(station_1_crossed.issue, navigation::KeepoutMaskIssue::kInvalidStation1Polygon);

  input = request();
  input.station_2_polygon_map = {
    {0.2, 0.2}, {1.8, 1.8}, {0.2, 1.8}, {1.8, 0.2}};
  const auto crossed = navigation::make_keepout_mask(input);
  EXPECT_FALSE(crossed.mask.has_value());
  EXPECT_EQ(crossed.issue, navigation::KeepoutMaskIssue::kInvalidStation2Polygon);

  input = request();
  input.station_3_polygon_map[0].x_m = 5.0;
  const auto outside = navigation::make_keepout_mask(input);
  EXPECT_FALSE(outside.mask.has_value());
  EXPECT_EQ(outside.issue, navigation::KeepoutMaskIssue::kInvalidStation3Polygon);

  input = request();
  input.station_2_polygon_map[0].x_m = std::numeric_limits<double>::quiet_NaN();
  const auto non_finite = navigation::make_keepout_mask(input);
  EXPECT_FALSE(non_finite.mask.has_value());
  EXPECT_EQ(non_finite.issue, navigation::KeepoutMaskIssue::kInvalidStation2Polygon);
}

TEST(KeepoutMaskCore, RequiresActiveKeepoutsButLeavesOtherObstaclesToNav2)
{
  auto input = request();
  input.station_2_occupied = true;
  const auto result = navigation::make_keepout_mask(input);
  ASSERT_TRUE(result.mask.has_value()) << result.detail;
  input.station_3_occupied = true;
  const auto reviewed = navigation::make_keepout_mask(input);
  ASSERT_TRUE(reviewed.mask.has_value()) << reviewed.detail;

  auto global_costmap = applied_costmap(*result.mask);
  EXPECT_TRUE(navigation::keepout_mask_applied_to_costmap(
      *result.mask, *reviewed.mask, global_costmap));

  const auto occupied = std::find(
    result.mask->data.begin(), result.mask->data.end(), 100);
  ASSERT_NE(occupied, result.mask->data.end());
  const auto index = static_cast<std::size_t>(
    std::distance(result.mask->data.begin(), occupied));
  global_costmap.data[index] = 253U;
  EXPECT_FALSE(navigation::keepout_mask_applied_to_costmap(
      *result.mask, *reviewed.mask, global_costmap));

  global_costmap = applied_costmap(*result.mask);
  std::size_t cleared_index = 0U;
  while (cleared_index < reviewed.mask->data.size() &&
    !(reviewed.mask->data[cleared_index] == 100 &&
    result.mask->data[cleared_index] == 0))
  {
    ++cleared_index;
  }
  ASSERT_LT(cleared_index, reviewed.mask->data.size());
  global_costmap.data[cleared_index] = 254U;
  EXPECT_TRUE(navigation::keepout_mask_applied_to_costmap(
      *result.mask, *reviewed.mask, global_costmap));
  global_costmap.data[cleared_index] = 255U;
  EXPECT_TRUE(navigation::keepout_mask_applied_to_costmap(
      *result.mask, *reviewed.mask, global_costmap));

  global_costmap = applied_costmap(*result.mask);
  global_costmap.header.frame_id = "other_map";
  EXPECT_FALSE(navigation::keepout_mask_applied_to_costmap(
      *result.mask, *reviewed.mask, global_costmap));
}
