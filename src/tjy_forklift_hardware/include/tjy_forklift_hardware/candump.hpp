#ifndef TJY_FORKLIFT_HARDWARE__CANDUMP_HPP_
#define TJY_FORKLIFT_HARDWARE__CANDUMP_HPP_

#include <cstddef>
#include <cstdint>
#include <istream>
#include <optional>
#include <string>
#include <vector>

namespace tjy_forklift_hardware
{

enum class FrameDirection {kReceive, kTransmit, kUnknown};
enum class IdentifierFormat {kStandard, kExtended};
enum class FrameKind {kClassicData, kRemoteRequest, kError, kCanFd};

struct CandumpRecord
{
  std::size_t line_number{};
  std::optional<double> timestamp_s;
  std::string interface_name;
  FrameDirection direction{FrameDirection::kUnknown};
  IdentifierFormat identifier_format{IdentifierFormat::kStandard};
  FrameKind kind{FrameKind::kClassicData};
  std::uint32_t id{};
  std::uint8_t dlc{};
  std::vector<std::uint8_t> data;
};

struct CandumpCapture
{
  std::string source_name;
  std::string interface_name;
  std::optional<double> first_timestamp_s;
  std::optional<double> last_timestamp_s;
  std::vector<CandumpRecord> records;
};

std::optional<CandumpRecord> parse_candump_line(
  const std::string & line, std::size_t line_number);
CandumpCapture parse_candump_stream(std::istream & input, const std::string & source_name);
CandumpCapture parse_candump_file(const std::string & path);

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__CANDUMP_HPP_
