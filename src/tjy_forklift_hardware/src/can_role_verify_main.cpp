#include <iostream>
#include <stdexcept>
#include <string>

#include "tjy_forklift_hardware/candump.hpp"
#include "tjy_forklift_hardware/role_verifier.hpp"

namespace hw = tjy_forklift_hardware;

namespace
{

std::string json_escape(const std::string & value)
{
  std::string result;
  for (const char character : value) {
    switch (character) {
      case '\\': result += "\\\\"; break;
      case '"': result += "\\\""; break;
      case '\n': result += "\\n"; break;
      case '\r': result += "\\r"; break;
      case '\t': result += "\\t"; break;
      default: result += character; break;
    }
  }
  return result;
}

void print_analysis(const hw::CandumpCapture & capture, const hw::CaptureRoleAnalysis & analysis)
{
  std::cout << "{\"interface\":\"" << json_escape(capture.interface_name)
            << "\",\"candidate\":\"" << hw::passive_role_name(analysis.candidate)
            << "\",\"records\":" << capture.records.size()
            << ",\"rx\":" << analysis.receive_count
            << ",\"tx\":" << analysis.transmit_count
            << ",\"unknown_direction\":" << analysis.unknown_direction_count
            << ",\"ambiguous_080\":" << analysis.ambiguous_080_count
            << ",\"non_data\":" << analysis.non_data_count
            << ",\"error_frames\":" << analysis.error_frame_count
            << ",\"remote_requests\":" << analysis.remote_request_count
            << ",\"can_fd\":" << analysis.can_fd_count << "}";
}

void print_blockers(const std::vector<std::string> & blockers)
{
  std::cout << "[";
  for (std::size_t index = 0; index < blockers.size(); ++index) {
    if (index != 0U) {
      std::cout << ",";
    }
    std::cout << "\"" << json_escape(blockers[index]) << "\"";
  }
  std::cout << "]";
}

int print_input_error(const std::string & error)
{
  std::cout << "{\"schema_version\":1,\"verdict\":\"INPUT_ERROR\","
               "\"safe_no_io\":true,\"error\":\""
            << json_escape(error) << "\"}\n";
  return 2;
}

}  // namespace

int main(int argc, char ** argv)
{
  std::string steering_path;
  std::string drive_lift_path;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if ((argument == "--steering-log" || argument == "--drive-lift-log") &&
      index + 1 < argc)
    {
      const std::string value = argv[++index];
      if (argument == "--steering-log") {
        steering_path = value;
      } else {
        drive_lift_path = value;
      }
    } else {
      return print_input_error(
        "usage: tjy_can_role_verify --steering-log PATH --drive-lift-log PATH");
    }
  }
  if (steering_path.empty() || drive_lift_path.empty() || steering_path == drive_lift_path) {
    return print_input_error("two distinct candump paths are required");
  }

  try {
    const auto steering = hw::parse_candump_file(steering_path);
    const auto drive_lift = hw::parse_candump_file(drive_lift_path);
    const auto result = hw::verify_dual_passive_roles(steering, drive_lift);
    std::cout << "{\"schema_version\":1,\"verdict\":\""
              << (result.verified ? "PASS" : "NOT_VERIFIED")
              << "\",\"safe_no_io\":true,\"steering\":";
    print_analysis(steering, result.steering);
    std::cout << ",\"drive_lift\":";
    print_analysis(drive_lift, result.drive_lift);
    std::cout << ",\"blockers\":";
    print_blockers(result.blockers);
    std::cout << "}\n";
    return result.verified ? 0 : 1;
  } catch (const std::exception & error) {
    return print_input_error(error.what());
  }
}
