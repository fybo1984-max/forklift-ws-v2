#ifndef TJY_FORKLIFT_SENSORS__OLEI_UDP_LIFECYCLE_NODE_HPP_
#define TJY_FORKLIFT_SENSORS__OLEI_UDP_LIFECYCLE_NODE_HPP_

#include <memory>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "tjy_forklift_interfaces/msg/olei_sensor_health.hpp"
#include "tjy_forklift_sensors/olei_udp_runtime.hpp"

namespace tjy_forklift_sensors
{

class OleiUdpLifecycleNode final : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit OleiUdpLifecycleNode(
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
  void publish_result(const OleiUdpPollResult & result);
  void publish_health(const std::vector<OleiChannelHealth> & health);
  void clear_runtime() noexcept;

  SensorConfiguration sensors_;
  std::unique_ptr<OleiUdpRuntime> runtime_;
  std::vector<rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::LaserScan>::SharedPtr>
  scan_publishers_;
  std::vector<rclcpp_lifecycle::LifecyclePublisher<
      tjy_forklift_interfaces::msg::OleiSensorHealth>::SharedPtr> health_publishers_;
  rclcpp::TimerBase::SharedPtr poll_timer_;
  rclcpp::TimerBase::SharedPtr health_timer_;
};

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__OLEI_UDP_LIFECYCLE_NODE_HPP_
