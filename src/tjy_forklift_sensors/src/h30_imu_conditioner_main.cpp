#include <functional>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "tjy_forklift_sensors/h30_imu_conditioner.hpp"
#include "tjy_forklift_sensors/installed_sensor_configuration.hpp"

namespace tjy_forklift_sensors
{

class H30ImuConditionerNode final : public rclcpp::Node
{
public:
  explicit H30ImuConditionerNode(const SensorConfiguration & sensors)
  : Node("forklift_h30_imu_conditioner")
  {
    frame_id_ = sensors.h30_imu.frame_id;
    gyro_bias_radps_ = sensors.h30_imu.insertion_gyro_bias_radps;

    // SensorDataQoS matches the H30 streaming semantics. Topic identity,
    // coordinate frame and installed bias remain owned solely by sensors.yaml.
    const auto qos = rclcpp::SensorDataQoS();
    publisher_ = create_publisher<sensor_msgs::msg::Imu>(
      sensors.h30_imu.conditioned_topic, qos);
    subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      sensors.h30_imu.raw_topic, qos,
      std::bind(&H30ImuConditionerNode::on_imu, this, std::placeholders::_1));
    RCLCPP_INFO(
      get_logger(), "configured H30 conditioner %s -> %s in frame %s",
      sensors.h30_imu.raw_topic.c_str(), sensors.h30_imu.conditioned_topic.c_str(),
      frame_id_.c_str());
  }

private:
  void on_imu(const sensor_msgs::msg::Imu::ConstSharedPtr input)
  {
    const auto result = condition_h30_imu(*input, frame_id_, gyro_bias_radps_);
    if (!result.publishable()) {
      // Invalid IMU data must be visible and must not refresh downstream
      // localization freshness with a fabricated or misframed sample.
      RCLCPP_ERROR(
        get_logger(), "discarding H30 sample: %s (received frame='%s', expected='%s')",
        h30_condition_status_name(result.status), input->header.frame_id.c_str(),
        frame_id_.c_str());
      return;
    }
    publisher_->publish(result.message);
  }

  std::string frame_id_;
  std::array<double, 3> gyro_bias_radps_{};
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
};

}  // namespace tjy_forklift_sensors

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    const auto config = tjy_forklift_sensors::load_installed_sensor_configuration();
    rclcpp::spin(
      std::make_shared<tjy_forklift_sensors::H30ImuConditionerNode>(config.sensors));
  } catch (const std::exception & error) {
    RCLCPP_FATAL(
      rclcpp::get_logger("forklift_h30_imu_conditioner"),
      "H30 conditioner configuration rejected: %s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
