#include "tjy_forklift_sensors/h30_imu_conditioner.hpp"

#include <algorithm>
#include <cmath>

namespace tjy_forklift_sensors
{
namespace
{

bool finite_vector(const geometry_msgs::msg::Vector3 & vector)
{
  return std::isfinite(vector.x) && std::isfinite(vector.y) && std::isfinite(vector.z);
}

bool finite_orientation(const geometry_msgs::msg::Quaternion & orientation)
{
  return std::isfinite(orientation.x) && std::isfinite(orientation.y) &&
         std::isfinite(orientation.z) && std::isfinite(orientation.w);
}

template<std::size_t Size>
bool finite_array(const std::array<double, Size> & values)
{
  return std::all_of(
    values.begin(), values.end(), [](double value) {return std::isfinite(value);});
}

bool finite_measurements(const sensor_msgs::msg::Imu & message)
{
  return finite_orientation(message.orientation) &&
         finite_vector(message.angular_velocity) &&
         finite_vector(message.linear_acceleration) &&
         finite_array(message.orientation_covariance) &&
         finite_array(message.angular_velocity_covariance) &&
         finite_array(message.linear_acceleration_covariance);
}

}  // namespace

H30ConditionResult condition_h30_imu(
  const sensor_msgs::msg::Imu & input,
  const std::string & expected_frame_id,
  const std::array<double, 3> & gyro_bias_radps)
{
  H30ConditionResult result;
  if (expected_frame_id.empty() || input.header.frame_id != expected_frame_id) {
    result.status = H30ConditionStatus::kFrameMismatch;
    return result;
  }
  if (!finite_measurements(input)) {
    result.status = H30ConditionStatus::kNonFiniteInput;
    return result;
  }
  if (!finite_array(gyro_bias_radps)) {
    result.status = H30ConditionStatus::kNonFiniteBias;
    return result;
  }

  result.message = input;
  result.message.angular_velocity.x -= gyro_bias_radps[0];
  result.message.angular_velocity.y -= gyro_bias_radps[1];
  result.message.angular_velocity.z -= gyro_bias_radps[2];
  if (!finite_vector(result.message.angular_velocity)) {
    result.status = H30ConditionStatus::kNonFiniteOutput;
    return result;
  }
  result.status = H30ConditionStatus::kAccepted;
  return result;
}

const char * h30_condition_status_name(H30ConditionStatus status) noexcept
{
  switch (status) {
    case H30ConditionStatus::kAccepted:
      return "accepted";
    case H30ConditionStatus::kFrameMismatch:
      return "frame_mismatch";
    case H30ConditionStatus::kNonFiniteInput:
      return "non_finite_input";
    case H30ConditionStatus::kNonFiniteBias:
      return "non_finite_bias";
    case H30ConditionStatus::kNonFiniteOutput:
      return "non_finite_output";
  }
  return "unknown";
}

}  // namespace tjy_forklift_sensors
