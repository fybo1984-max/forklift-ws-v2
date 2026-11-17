#ifndef TJY_FORKLIFT_SENSORS__H30_SERIAL_LIFECYCLE_NODE_HPP_
#define TJY_FORKLIFT_SENSORS__H30_SERIAL_LIFECYCLE_NODE_HPP_

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "tjy_forklift_interfaces/msg/h30_sensor_health.hpp"
#include "tjy_forklift_sensors/h30_serial_runtime.hpp"

namespace tjy_forklift_sensors
{

class H30SerialLifecycleNode final : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit H30SerialLifecycleNode(
    SensorConfiguration sensors,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

protected:
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  void on_poll_timer();
  void on_health_timer();
  void publish_health(const H30RuntimeHealth & health);
  void clear_runtime() noexcept;

  SensorConfiguration sensors_;
  std::unique_ptr<H30SerialRuntime> runtime_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<
    tjy_forklift_interfaces::msg::H30SensorHealth>::SharedPtr health_publisher_;
  rclcpp::TimerBase::SharedPtr poll_timer_;
  rclcpp::TimerBase::SharedPtr health_timer_;
};

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__H30_SERIAL_LIFECYCLE_NODE_HPP_
