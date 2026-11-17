#include "tjy_forklift_sensors/h30_serial_lifecycle_node.hpp"

#include <chrono>
#include <functional>
#include <string>
#include <utility>

namespace tjy_forklift_sensors
{

static_assert(
  static_cast<std::uint8_t>(H30RuntimeState::kFault) ==
  tjy_forklift_interfaces::msg::H30SensorHealth::STATE_FAULT);
static_assert(
  static_cast<std::uint16_t>(H30RuntimeReason::kRuntimeException) ==
  tjy_forklift_interfaces::msg::H30SensorHealth::REASON_RUNTIME_EXCEPTION);
static_assert(
  static_cast<std::uint16_t>(H30RuntimeReason::kRevisionExhausted) ==
  tjy_forklift_interfaces::msg::H30SensorHealth::REASON_REVISION_EXHAUSTED);

H30SerialLifecycleNode::H30SerialLifecycleNode(
  SensorConfiguration sensors, const rclcpp::NodeOptions & options)
: LifecycleNode("forklift_h30_serial", options), sensors_(std::move(sensors))
{
  // Construction is inert. Only explicit lifecycle activation may open the
  // receive-only serial descriptor.
}

H30SerialLifecycleNode::CallbackReturn H30SerialLifecycleNode::on_configure(
  const rclcpp_lifecycle::State &)
{
  try {
    if (!sensors_.h30_imu.serial_runtime.enabled) {
      RCLCPP_ERROR(
        get_logger(),
        "H30 serial runtime is disabled in sensors.yaml; no publishers or serial device created");
      clear_runtime();
      return CallbackReturn::FAILURE;
    }
    runtime_ = std::make_unique<H30SerialRuntime>(
      sensors_, make_linux_h30_source(sensors_));
    imu_publisher_ = create_publisher<sensor_msgs::msg::Imu>(
      sensors_.h30_imu.raw_topic, rclcpp::SensorDataQoS().keep_last(5));
    health_publisher_ = create_publisher<tjy_forklift_interfaces::msg::H30SensorHealth>(
      sensors_.h30_imu.serial_runtime.health_topic,
      rclcpp::QoS(1).reliable().transient_local());
    RCLCPP_WARN(
      get_logger(),
      "configured receive-only H30 runtime; serial remains closed until explicit activation");
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "H30 serial configure rejected: %s", error.what());
    clear_runtime();
    return CallbackReturn::FAILURE;
  }
}

H30SerialLifecycleNode::CallbackReturn H30SerialLifecycleNode::on_activate(
  const rclcpp_lifecycle::State &)
{
  if (!runtime_ || !imu_publisher_ || !health_publisher_) {
    RCLCPP_ERROR(get_logger(), "H30 serial runtime is not configured");
    return CallbackReturn::FAILURE;
  }
  try {
    std::string detail;
    if (!runtime_->activate(H30SerialRuntime::Clock::now(), detail)) {
      RCLCPP_ERROR(get_logger(), "H30 serial activation failed: %s", detail.c_str());
      return CallbackReturn::FAILURE;
    }
    imu_publisher_->on_activate();
    health_publisher_->on_activate();
    publish_health(runtime_->health());
    poll_timer_ = create_wall_timer(
      std::chrono::milliseconds(sensors_.h30_imu.serial_runtime.poll_period_ms),
      std::bind(&H30SerialLifecycleNode::on_poll_timer, this));
    health_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(sensors_.bringup.heartbeat_period_s)),
      std::bind(&H30SerialLifecycleNode::on_health_timer, this));
    RCLCPP_WARN(
      get_logger(),
      "receive-only H30 serial activated; this node has no CAN or vehicle command output");
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    poll_timer_.reset();
    runtime_->deactivate();
    if (imu_publisher_->is_activated()) {
      imu_publisher_->on_deactivate();
    }
    if (health_publisher_->is_activated()) {
      health_publisher_->on_deactivate();
    }
    RCLCPP_ERROR(get_logger(), "H30 activation rolled back: %s", error.what());
    return CallbackReturn::FAILURE;
  }
}

H30SerialLifecycleNode::CallbackReturn H30SerialLifecycleNode::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  poll_timer_.reset();
  health_timer_.reset();
  if (runtime_) {
    runtime_->deactivate();
    publish_health(runtime_->health());
  }
  if (imu_publisher_ && imu_publisher_->is_activated()) {
    imu_publisher_->on_deactivate();
  }
  if (health_publisher_ && health_publisher_->is_activated()) {
    health_publisher_->on_deactivate();
  }
  return CallbackReturn::SUCCESS;
}

H30SerialLifecycleNode::CallbackReturn H30SerialLifecycleNode::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  clear_runtime();
  return CallbackReturn::SUCCESS;
}

H30SerialLifecycleNode::CallbackReturn H30SerialLifecycleNode::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  poll_timer_.reset();
  health_timer_.reset();
  if (runtime_) {
    runtime_->deactivate();
    publish_health(runtime_->health());
  }
  clear_runtime();
  return CallbackReturn::SUCCESS;
}

void H30SerialLifecycleNode::on_poll_timer()
{
  if (!runtime_ || !runtime_->active()) {
    return;
  }
  try {
    const auto result = runtime_->poll(H30SerialRuntime::Clock::now());
    if (imu_publisher_->is_activated()) {
      for (const auto & sample : result.samples) {
        imu_publisher_->publish(sample);
      }
    }
  } catch (const std::exception & error) {
    // An operational sensor fault must keep the process and diagnostics alive.
    runtime_->record_runtime_exception(error.what());
    publish_health(runtime_->health());
    RCLCPP_ERROR(get_logger(), "H30 receive cycle held safe: %s", error.what());
  }
}

void H30SerialLifecycleNode::on_health_timer()
{
  if (runtime_ && runtime_->active()) {
    publish_health(runtime_->health());
  }
}

void H30SerialLifecycleNode::publish_health(const H30RuntimeHealth & health)
{
  if (!health_publisher_ || !health_publisher_->is_activated()) {
    return;
  }
  tjy_forklift_interfaces::msg::H30SensorHealth message;
  message.header.stamp = now();
  message.header.frame_id = health.frame_id;
  message.source_stamp = health.source_stamp;
  message.frame_id = health.frame_id;
  message.serial_port = health.serial_port;
  message.baud_rate = health.baud_rate;
  message.expected_rate_hz = health.expected_rate_hz;
  message.state = static_cast<std::uint8_t>(health.state);
  message.reason = static_cast<std::uint16_t>(health.reason);
  message.serial_open = health.serial_open;
  message.sample_valid = health.sample_valid;
  message.fault_latched = health.fault_latched;
  message.bytes_received = health.bytes_received;
  message.frames_received = health.frames_received;
  message.frames_rejected = health.frames_rejected;
  message.samples_published = health.samples_published;
  message.sample_revision = health.sample_revision;
  message.health_revision = health.health_revision;
  message.last_tid = health.last_tid;
  message.detail = health.detail;
  health_publisher_->publish(message);
}

void H30SerialLifecycleNode::clear_runtime() noexcept
{
  poll_timer_.reset();
  health_timer_.reset();
  if (runtime_) {
    runtime_->deactivate();
  }
  runtime_.reset();
  health_publisher_.reset();
  imu_publisher_.reset();
}

}  // namespace tjy_forklift_sensors
