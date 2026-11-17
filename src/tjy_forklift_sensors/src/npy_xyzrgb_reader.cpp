#include "tjy_forklift_sensors/npy_xyzrgb_reader.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <limits>
#include <regex>
#include <stdexcept>
#include <string>

namespace tjy_forklift_sensors
{
namespace
{

std::uint16_t little_endian_u16(const std::array<unsigned char, 2> & bytes)
{
  return static_cast<std::uint16_t>(bytes[0]) |
         static_cast<std::uint16_t>(bytes[1]) << 8U;
}

float little_endian_float(const unsigned char * bytes)
{
  const std::uint32_t bits = static_cast<std::uint32_t>(bytes[0]) |
    static_cast<std::uint32_t>(bytes[1]) << 8U |
    static_cast<std::uint32_t>(bytes[2]) << 16U |
    static_cast<std::uint32_t>(bytes[3]) << 24U;
  float output = 0.0F;
  static_assert(sizeof(output) == sizeof(bits), "float32 is required");
  std::memcpy(&output, &bits, sizeof(output));
  return output;
}

void read_exact(std::istream & input, char * data, std::size_t size, const char * field)
{
  input.read(data, static_cast<std::streamsize>(size));
  if (input.gcount() != static_cast<std::streamsize>(size)) {
    throw std::invalid_argument(std::string("truncated NPY ") + field);
  }
}

}  // namespace

std::vector<PointXyzRgb> read_npy_xyzrgb(
  std::istream & input, std::size_t maximum_points)
{
  if (maximum_points == 0U) {
    throw std::invalid_argument("NPY point bound must be positive");
  }
  std::array<unsigned char, 8> prefix{};
  read_exact(
    input, reinterpret_cast<char *>(prefix.data()), prefix.size(), "prefix");
  constexpr std::array<unsigned char, 6> kMagic{0x93U, 'N', 'U', 'M', 'P', 'Y'};
  if (!std::equal(kMagic.begin(), kMagic.end(), prefix.begin()) ||
    prefix[6] != 1U || prefix[7] != 0U)
  {
    throw std::invalid_argument("NPY must use the version-1 NUMPY container");
  }
  std::array<unsigned char, 2> header_size_bytes{};
  read_exact(
    input, reinterpret_cast<char *>(header_size_bytes.data()),
    header_size_bytes.size(), "header length");
  const auto header_size = little_endian_u16(header_size_bytes);
  if (header_size == 0U || header_size > 4096U) {
    throw std::invalid_argument("NPY header length is outside the admitted evidence format");
  }
  std::string header(header_size, '\0');
  read_exact(input, header.data(), header.size(), "header");
  if (header.back() != '\n' ||
    !std::regex_search(header, std::regex("['\"]descr['\"]\\s*:\\s*['\"]<f4['\"]")) ||
    !std::regex_search(
      header, std::regex("['\"]fortran_order['\"]\\s*:\\s*False")))
  {
    throw std::invalid_argument(
            "NPY must be little-endian float32 in row-major order");
  }
  std::smatch shape;
  if (!std::regex_search(
      header, shape,
      std::regex("['\"]shape['\"]\\s*:\\s*\\(\\s*([0-9]+)\\s*,\\s*4\\s*\\)")))
  {
    throw std::invalid_argument("NPY shape must be [N,4]");
  }
  std::size_t point_count = 0U;
  try {
    const auto parsed = std::stoull(shape[1].str());
    if (parsed > static_cast<unsigned long long>(maximum_points) ||
      parsed > static_cast<unsigned long long>(std::numeric_limits<std::size_t>::max()))
    {
      throw std::invalid_argument("NPY point count exceeds the configured bound");
    }
    point_count = static_cast<std::size_t>(parsed);
  } catch (const std::invalid_argument &) {
    throw;
  } catch (const std::exception &) {
    throw std::invalid_argument("NPY point count is invalid");
  }

  std::vector<PointXyzRgb> output;
  output.reserve(point_count);
  std::array<unsigned char, 16> record{};
  for (std::size_t index = 0U; index < point_count; ++index) {
    read_exact(
      input, reinterpret_cast<char *>(record.data()), record.size(), "point payload");
    const float x = little_endian_float(record.data());
    const float y = little_endian_float(record.data() + 4U);
    const float z = little_endian_float(record.data() + 8U);
    const std::uint32_t rgb = static_cast<std::uint32_t>(record[12]) |
      static_cast<std::uint32_t>(record[13]) << 8U |
      static_cast<std::uint32_t>(record[14]) << 16U |
      static_cast<std::uint32_t>(record[15]) << 24U;
    output.push_back({static_cast<double>(x), static_cast<double>(y), static_cast<double>(z),
      static_cast<std::uint8_t>((rgb >> 16U) & 0xffU),
      static_cast<std::uint8_t>((rgb >> 8U) & 0xffU),
      static_cast<std::uint8_t>(rgb & 0xffU)});
  }
  char trailing = '\0';
  if (input.read(&trailing, 1)) {
    throw std::invalid_argument("NPY payload contains trailing bytes");
  }
  if (!input.eof()) {
    throw std::invalid_argument("NPY payload read failed");
  }
  return output;
}

}  // namespace tjy_forklift_sensors
