#ifndef TJY_FORKLIFT_SENSORS__H30_IMU_CONDITIONER_HPP_
#define TJY_FORKLIFT_SENSORS__H30_IMU_CONDITIONER_HPP_

#include <array>
#include <string>

#include <sensor_msgs/msg/imu.hpp>

namespace tjy_forklift_sensors
{

enum class H30ConditionStatus
{
  kAccepted,
  kFrameMismatch,
  kNonFiniteInput,
  kNonFiniteBias,
  kNonFiniteOutput,
};

struct H30ConditionResult
{
  H30ConditionStatus status{H30ConditionStatus::kNonFiniteInput};
  sensor_msgs::msg::Imu message;

  bool publishable() const noexcept
  {
    return status == H30ConditionStatus::kAccepted;
  }
};

// Produces a value copy and subtracts the installed H30 stationary gyro bias
// in rad/s. It deliberately preserves every covariance field because no
// measured covariance contract has yet been admitted to sensors.yaml.
H30ConditionResult condition_h30_imu(
  const sensor_msgs::msg::Imu & input,
  const std::string & expected_frame_id,
  const std::array<double, 3> & gyro_bias_radps);

const char * h30_condition_status_name(H30ConditionStatus status) noexcept;

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__H30_IMU_CONDITIONER_HPP_
