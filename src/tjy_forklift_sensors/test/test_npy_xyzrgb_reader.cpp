#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <sstream>
#include <string>

#include "tjy_forklift_sensors/npy_xyzrgb_reader.hpp"

namespace sensors = tjy_forklift_sensors;

namespace
{

void append_u16(std::string & bytes, std::uint16_t value)
{
  bytes.push_back(static_cast<char>(value & 0xffU));
  bytes.push_back(static_cast<char>((value >> 8U) & 0xffU));
}

void append_u32(std::string & bytes, std::uint32_t value)
{
  for (unsigned shift = 0U; shift < 32U; shift += 8U) {
    bytes.push_back(static_cast<char>((value >> shift) & 0xffU));
  }
}

void append_float(std::string & bytes, float value)
{
  std::uint32_t bits = 0U;
  std::memcpy(&bits, &value, sizeof(bits));
  append_u32(bytes, bits);
}

std::string fixture()
{
  std::string output("\x93NUMPY\x01\x00", 8U);
  const std::string header =
    "{'descr': '<f4', 'fortran_order': False, 'shape': (1, 4), }          \n";
  append_u16(output, static_cast<std::uint16_t>(header.size()));
  output += header;
  append_float(output, 0.25F);
  append_float(output, -0.5F);
  append_float(output, 1.75F);
  append_u32(output, 25U << 16U | 100U << 8U | 190U);
  return output;
}

}  // namespace

TEST(NpyXyzRgbReader, ReadsStrictLegacyEvidenceShapeAndPackedColour)
{
  std::istringstream input(fixture());
  const auto points = sensors::read_npy_xyzrgb(input, 10U);
  ASSERT_EQ(points.size(), 1U);
  EXPECT_DOUBLE_EQ(points.front().x_m, 0.25);
  EXPECT_DOUBLE_EQ(points.front().y_m, -0.5);
  EXPECT_DOUBLE_EQ(points.front().z_m, 1.75);
  EXPECT_EQ(points.front().red, 25U);
  EXPECT_EQ(points.front().green, 100U);
  EXPECT_EQ(points.front().blue, 190U);
}

TEST(NpyXyzRgbReader, RejectsWrongShapeTruncationTrailingDataAndPointOverflow)
{
  auto wrong_shape = fixture();
  const auto shape = wrong_shape.find("(1, 4)");
  wrong_shape.replace(shape, 6U, "(1, 3)");
  std::istringstream wrong_shape_input(wrong_shape);
  EXPECT_THROW(sensors::read_npy_xyzrgb(wrong_shape_input, 10U), std::invalid_argument);

  auto truncated = fixture();
  truncated.pop_back();
  std::istringstream truncated_input(truncated);
  EXPECT_THROW(sensors::read_npy_xyzrgb(truncated_input, 10U), std::invalid_argument);

  std::istringstream overflow_input(fixture());
  EXPECT_THROW(sensors::read_npy_xyzrgb(overflow_input, 0U), std::invalid_argument);

  auto trailing = fixture();
  trailing.push_back('x');
  std::istringstream trailing_input(trailing);
  EXPECT_THROW(sensors::read_npy_xyzrgb(trailing_input, 10U), std::invalid_argument);
}
