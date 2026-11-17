#include "tjy_forklift_hardware/candump.hpp"

#include <cmath>
#include <fstream>
#include <regex>
#include <sstream>
#include <stdexcept>

namespace tjy_forklift_hardware
{
namespace
{

constexpr std::uint32_t kCanErrorFlag = 0x20000000U;
constexpr std::uint32_t kCanExtendedMask = 0x1FFFFFFFU;

const std::regex kCompactPattern(
  R"(^\s*(?:\(([0-9]+(?:\.[0-9]+)?)\)\s+)?([A-Za-z0-9_.:-]+)\s+([0-9A-Fa-f]{3}|[0-9A-Fa-f]{8})(##|#)([^\s]*)\s*$)");
const std::regex kSpacedPattern(
  R"(^\s*(?:\(([0-9]+(?:\.[0-9]+)?)\)\s+)?([A-Za-z0-9_.:-]+)\s+(?:(RX|TX)\s+-\s+-\s+)?([0-9A-Fa-f]{3}|[0-9A-Fa-f]{8})\s+\[([0-8])\]\s*((?:[0-9A-Fa-f]{2}(?:\s+|$))*)$)");
const std::regex kSpacedErrorPattern(
  R"(^\s*(?:\(([0-9]+(?:\.[0-9]+)?)\)\s+)?([A-Za-z0-9_.:-]+)\s+(?:(RX|TX)\s+-\s+-\s+)?([0-9A-Fa-f]{8})\s+\[([0-8])\]\s*((?:[0-9A-Fa-f]{2}\s*)*)\s+ERRORFRAME\s*$)");
const std::regex kErrorDetailPattern(
  R"(^\s+([0-9A-Fa-f]{8})\s+\[([0-8])\]\s+((?:[0-9A-Fa-f]{2}\s*)*)\s+ERRORFRAME\s*$)");

double parse_timestamp(const std::string & token)
{
  const double value = std::stod(token);
  if (!std::isfinite(value)) {
    throw std::invalid_argument("timestamp is not finite");
  }
  return value;
}

std::uint32_t parse_id(const std::string & token, FrameKind * kind)
{
  const auto value = static_cast<std::uint32_t>(std::stoul(token, nullptr, 16));
  if ((value & kCanErrorFlag) != 0U) {
    *kind = FrameKind::kError;
    return value;
  }
  if (token.size() == 8U && value > kCanExtendedMask) {
    throw std::invalid_argument("extended CAN identifier exceeds 29 bits");
  }
  return value;
}

std::vector<std::uint8_t> parse_compact_bytes(const std::string & token)
{
  if (token.size() % 2U != 0U) {
    throw std::invalid_argument("compact payload has an odd hexadecimal length");
  }
  if (token.size() > 16U) {
    throw std::invalid_argument("Classic CAN payload exceeds eight bytes");
  }
  std::vector<std::uint8_t> bytes;
  for (std::size_t offset = 0; offset < token.size(); offset += 2U) {
    bytes.push_back(static_cast<std::uint8_t>(std::stoul(token.substr(offset, 2), nullptr, 16)));
  }
  return bytes;
}

std::vector<std::uint8_t> parse_spaced_bytes(const std::string & token)
{
  std::istringstream stream(token);
  std::string byte;
  std::vector<std::uint8_t> bytes;
  while (stream >> byte) {
    if (byte.size() != 2U) {
      throw std::invalid_argument("spaced payload byte is not two hexadecimal digits");
    }
    bytes.push_back(static_cast<std::uint8_t>(std::stoul(byte, nullptr, 16)));
  }
  return bytes;
}

FrameDirection parse_direction(const std::string & token)
{
  if (token == "RX") {
    return FrameDirection::kReceive;
  }
  if (token == "TX") {
    return FrameDirection::kTransmit;
  }
  return FrameDirection::kUnknown;
}

std::invalid_argument line_error(std::size_t line_number, const std::string & message)
{
  return std::invalid_argument("candump line " + std::to_string(line_number) + ": " + message);
}

}  // namespace

std::optional<CandumpRecord> parse_candump_line(
  const std::string & line, std::size_t line_number)
{
  const auto first = line.find_first_not_of(" \t\r\n");
  if (first == std::string::npos || line[first] == '#') {
    return std::nullopt;
  }

  try {
    std::smatch match;
    if (std::regex_match(line, match, kCompactPattern)) {
      CandumpRecord record;
      record.line_number = line_number;
      if (match[1].matched) {
        record.timestamp_s = parse_timestamp(match[1].str());
      }
      record.interface_name = match[2].str();
      const std::string id_token = match[3].str();
      record.identifier_format = id_token.size() == 3U ?
        IdentifierFormat::kStandard : IdentifierFormat::kExtended;
      record.kind = match[4].str() == "##" ? FrameKind::kCanFd : FrameKind::kClassicData;
      record.id = parse_id(id_token, &record.kind);
      const std::string payload = match[5].str();
      if (record.kind == FrameKind::kCanFd) {
        if (payload.empty() || payload.size() > 129U ||
          (payload.size() - 1U) % 2U != 0U ||
          payload.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos)
        {
          throw std::invalid_argument("malformed CAN FD payload");
        }
        record.dlc = 0;
      } else if (!payload.empty() && (payload[0] == 'R' || payload[0] == 'r')) {
        record.kind = FrameKind::kRemoteRequest;
        if (payload.size() > 2U ||
          (payload.size() == 2U && (payload[1] < '0' || payload[1] > '8')))
        {
          throw std::invalid_argument("malformed remote request DLC");
        }
        record.dlc = payload.size() == 1U ? 0U :
          static_cast<std::uint8_t>(payload[1] - '0');
      } else {
        record.data = parse_compact_bytes(payload);
        record.dlc = static_cast<std::uint8_t>(record.data.size());
      }
      return record;
    }

    const bool marked_error = std::regex_match(line, match, kSpacedErrorPattern);
    if (marked_error || std::regex_match(line, match, kSpacedPattern)) {
      CandumpRecord record;
      record.line_number = line_number;
      if (match[1].matched) {
        record.timestamp_s = parse_timestamp(match[1].str());
      }
      record.interface_name = match[2].str();
      record.direction = parse_direction(match[3].str());
      const std::string id_token = match[4].str();
      record.identifier_format = id_token.size() == 3U ?
        IdentifierFormat::kStandard : IdentifierFormat::kExtended;
      record.id = parse_id(id_token, &record.kind);
      record.dlc = static_cast<std::uint8_t>(std::stoul(match[5].str()));
      record.data = parse_spaced_bytes(match[6].str());
      if (record.data.size() != record.dlc) {
        throw std::invalid_argument("declared DLC does not match payload length");
      }
      if (marked_error && record.kind != FrameKind::kError) {
        throw std::invalid_argument("ERRORFRAME marker used on a data identifier");
      }
      return record;
    }
  } catch (const std::exception & error) {
    throw line_error(line_number, error.what());
  }

  throw line_error(line_number, "unrecognized or unsupported format");
}

CandumpCapture parse_candump_stream(std::istream & input, const std::string & source_name)
{
  CandumpCapture capture;
  capture.source_name = source_name;
  std::string line;
  std::size_t line_number = 0;
  std::optional<double> previous_timestamp;
  while (std::getline(input, line)) {
    ++line_number;
    std::smatch detail;
    if (std::regex_match(line, detail, kErrorDetailPattern)) {
      if (capture.records.empty() || capture.records.back().kind != FrameKind::kError) {
        throw line_error(line_number, "orphan candump -e error detail");
      }
      FrameKind detail_kind{FrameKind::kClassicData};
      const auto detail_id = parse_id(detail[1].str(), &detail_kind);
      const auto detail_dlc = static_cast<std::uint8_t>(std::stoul(detail[2].str()));
      const auto detail_data = parse_spaced_bytes(detail[3].str());
      const auto & prior = capture.records.back();
      if (detail_kind != FrameKind::kError || detail_id != prior.id ||
        detail_dlc != prior.dlc || detail_data != prior.data)
      {
        throw line_error(line_number, "candump -e error detail contradicts prior record");
      }
      continue;
    }
    const auto parsed = parse_candump_line(line, line_number);
    if (!parsed.has_value()) {
      continue;
    }
    if (capture.interface_name.empty()) {
      capture.interface_name = parsed->interface_name;
    } else if (capture.interface_name != parsed->interface_name) {
      throw line_error(line_number, "one capture file contains multiple interfaces");
    }
    if (parsed->timestamp_s.has_value()) {
      if (previous_timestamp.has_value() && *parsed->timestamp_s < *previous_timestamp) {
        throw line_error(line_number, "timestamps are not monotonic");
      }
      previous_timestamp = parsed->timestamp_s;
      if (!capture.first_timestamp_s.has_value()) {
        capture.first_timestamp_s = parsed->timestamp_s;
      }
      capture.last_timestamp_s = parsed->timestamp_s;
    }
    capture.records.push_back(*parsed);
  }
  if (capture.records.empty()) {
    throw std::invalid_argument(source_name + ": capture contains no CAN records");
  }
  return capture;
}

CandumpCapture parse_candump_file(const std::string & path)
{
  std::ifstream input(path);
  if (!input.is_open()) {
    throw std::invalid_argument("cannot open candump file: " + path);
  }
  return parse_candump_stream(input, path);
}

}  // namespace tjy_forklift_hardware
