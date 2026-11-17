#ifndef TJY_FORKLIFT_SENSORS__NPY_XYZRGB_READER_HPP_
#define TJY_FORKLIFT_SENSORS__NPY_XYZRGB_READER_HPP_

#include <istream>
#include <cstddef>
#include <vector>

#include "tjy_forklift_sensors/d435i_pallet_detector.hpp"

namespace tjy_forklift_sensors
{

// Read the exact legacy evidence payload format: little-endian float32 N x 4,
// where column four is PCL's bit-packed RGB float. NPZ decompression remains an
// offline shell concern so this reader adds no archive/runtime dependency.
std::vector<PointXyzRgb> read_npy_xyzrgb(
  std::istream & input, std::size_t maximum_points);

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__NPY_XYZRGB_READER_HPP_
