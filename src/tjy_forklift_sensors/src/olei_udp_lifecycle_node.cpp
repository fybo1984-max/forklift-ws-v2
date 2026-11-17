#include "tjy_forklift_sensors/olei_udp_lifecycle_node.hpp"

#include <chrono>
#include <functional>
#include <string>
#include <utility>

namespace tjy_forklift_sensors
{

static_assert(
  static_cast<std::uint8_t>(OleiChannelState::kFault) ==
  tjy_forklift_interfaces::msg::OleiSensorHealth::STATE_FAULT);
static_assert(
  static_cast<std::uint16_t>(OleiChannelReason::kRuntimeException) ==
  tjy_forklift_interfaces::msg::OleiSensorHealth::REASON_RUNTIME_EXCEPTION);
static_assert(
  static_cast<std::uint16_t>(OleiChannelReason::kRevisionExhausted) ==
  tjy_forklift_interfaces::msg::OleiSensorHealth::REASON_REVISION_EXHAUSTED);

OleiUdpLifecycleNode::OleiUdpLifecycleNode(
  SensorConfiguration sensors, const rclcpp::NodeOptions & options)
: LifecycleNode("forklift_olei_udp", options), sensors_(std::move(sensors))
{
  // Construction is inert. The executable preflight and explicit lifecycle
  // activation are both required before any receive-only socket can open.
}

OleiUdpLifecycleNode::CallbackReturn OleiUdpLifecycleNode::on_configure(
  const rclcpp_lifecycle::State &)
{
  try {
    if (!sensors_.olei_near_field.udp_runtime.enabled) {
      RCLCPP_ERROR(
        get_logger(),
        "OLEI UDP runtime is disabled in sensors.yaml; no publishers or sockets created");
      clear_runtime();
      return CallbackReturn::FAILURE;
    }

    runtime_ = std::make_unique<OleiUdpRuntime>(
      sensors_, make_linux_olei_udp_sources(sensors_));
    scan_publishers_.reserve(sensors_.olei_near_field.sensors.size());
    health_publishers_.reserve(sensors_.olei_near_field.sensors.size());
    for (const auto & sensor : sensors_.olei_near_field.sensors) {
      scan_publishers_.push_back(
        create_publisher<sensor_msgs::msg::LaserScan>(
          sensor.topic, rclcpp::SensorDataQoS().keep_last(1)));
      health_publishers_.push_back(
        create_publisher<tjy_forklift_interfaces::msg::OleiSensorHealth>(
          sensor.health_topic, rclcpp::QoS(1).reliable().transient_local()));
    }
    RCLCPP_WARN(
      get_logger(),
      "configured receive-only OLEI runtime; sockets remain closed until explicit activation");
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "OLEI UDP configure rejected: %s", error.what());
    clear_runtime();
    return CallbackReturn::FAILURE;
  }
}

OleiUdpLifecycleNode::CallbackReturn OleiUdpLifecycleNode::on_activate(
  const rclcpp_lifecycle::State &)
{
  if (!runtime_ || scan_publishers_.size() != sensors_.olei_near_field.sensors.size() ||
    health_publishers_.size() != sensors_.olei_near_field.sensors.size())
  {
    RCLCPP_ERROR(get_logger(), "OLEI UDP runtime is not configured");
    return CallbackReturn::FAILURE;
  }

  try {
    std::string detail;
    if (!runtime_->activate(OleiUdpRuntime::Clock::now(), detail)) {
      RCLCPP_ERROR(
        get_logger(), "OLEI all-or-none socket activation failed: %s", detail.c_str());
      return CallbackReturn::FAILURE;
    }
    for (auto & publisher : scan_publishers_) {
      publisher->on_activate();
    }
    for (auto & publisher : health_publishers_) {
      publisher->on_activate();
    }
    publish_health(runtime_->health());
    poll_timer_ = create_wall_timer(
      std::chrono::milliseconds(sensors_.olei_near_field.udp_runtime.poll_period_ms),
      std::bind(&OleiUdpLifecycleNode::on_poll_timer, this));
    health_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(sensors_.bringup.heartbeat_period_s)),
      std::bind(&OleiUdpLifecycleNode::on_health_timer, this));
    RCLCPP_WARN(
      get_logger(),
      "three receive-only OLEI sockets activated; this node has no CAN or command output");
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    poll_timer_.reset();
    runtime_->deactivate();
    for (auto & publisher : scan_publishers_) {
      if (publisher->is_activated()) {
        publisher->on_deactivate();
      }
    }
    for (auto & publisher : health_publishers_) {
      if (publisher->is_activated()) {
        publisher->on_deactivate();
      }
    }
    RCLCPP_ERROR(
      get_logger(), "OLEI lifecycle activation rolled back: %s", error.what());
    return CallbackReturn::FAILURE;
  }
}

OleiUdpLifecycleNode::CallbackReturn OleiUdpLifecycleNode::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  poll_timer_.reset();
  health_timer_.reset();
  if (runtime_) {
    runtime_->deactivate();
    publish_health(runtime_->health());
  }
  for (auto & publisher : scan_publishers_) {
    if (publisher->is_activated()) {
      publisher->on_deactivate();
    }
  }
  for (auto & publisher : health_publishers_) {
    if (publisher->is_activated()) {
      publisher->on_deactivate();
    }
  }
  return CallbackReturn::SUCCESS;
}

OleiUdpLifecycleNode::CallbackReturn OleiUdpLifecycleNode::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  clear_runtime();
  return CallbackReturn::SUCCESS;
}

OleiUdpLifecycleNode::CallbackReturn OleiUdpLifecycleNode::on_shutdown(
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

void OleiUdpLifecycleNode::on_poll_timer()
{
  if (!runtime_ || !runtime_->active()) {
    return;
  }
  try {
    publish_result(runtime_->poll(OleiUdpRuntime::Clock::now()));
  } catch (const std::exception & error) {
    // The process remains alive. Existing scans age out in downstream safety;
    // no exception is allowed to turn a sensor hold into process termination.
    RCLCPP_ERROR(get_logger(), "OLEI receive cycle failed closed: %s", error.what());
    publish_health(runtime_->health());
  }
}

void OleiUdpLifecycleNode::on_health_timer()
{
  if (runtime_ && runtime_->active()) {
    publish_health(runtime_->health());
  }
}

void OleiUdpLifecycleNode::publish_result(const OleiUdpPollResult & result)
{
  for (const auto & produced : result.scans) {
    if (produced.sensor_index >= scan_publishers_.size()) {
      RCLCPP_ERROR(get_logger(), "OLEI runtime returned an invalid sensor index");
      continue;
    }
    const auto & publisher = scan_publishers_[produced.sensor_index];
    if (publisher->is_activated()) {
      publisher->publish(produced.scan);
    }
  }
}

void OleiUdpLifecycleNode::publish_health(const std::vector<OleiChannelHealth> & health)
{
  if (health.size() != health_publishers_.size()) {
    RCLCPP_ERROR(get_logger(), "OLEI health vector does not match configured sensors");
    return;
  }
  const auto published_at = now();
  for (std::size_t index = 0U; index < health.size(); ++index) {
    const auto & source = health[index];
    auto message = tjy_forklift_interfaces::msg::OleiSensorHealth();
    message.header.stamp = published_at;
    message.header.frame_id = source.frame_id;
    message.source_stamp = source.source_stamp;
    message.sensor_name = source.sensor_name;
    message.frame_id = source.frame_id;
    message.expected_source_ip = source.expected_source_ip;
    message.bound_destination_ip = source.bound_destination_ip;
    message.bound_destination_port = source.bound_destination_port;
    message.state = static_cast<std::uint8_t>(source.state);
    message.reason = static_cast<std::uint16_t>(source.reason);
    message.socket_open = source.socket_open;
    message.source_identity_valid = source.source_identity_valid;
    message.scan_valid = source.scan_valid;
    message.fault_latched = source.fault_latched;
    message.datagrams_received = source.datagrams_received;
    message.datagrams_rejected = source.datagrams_rejected;
    message.scans_published = source.scans_published;
    message.scan_revision = source.scan_revision;
    message.health_revision = source.health_revision;
    message.detail = source.detail;
    if (health_publishers_[index]->is_activated()) {
      health_publishers_[index]->publish(message);
    }
  }
}

void OleiUdpLifecycleNode::clear_runtime() noexcept
{
  poll_timer_.reset();
  health_timer_.reset();
  if (runtime_) {
    runtime_->deactivate();
  }
  runtime_.reset();
  health_publishers_.clear();
  scan_publishers_.clear();
}

}  // namespace tjy_forklift_sensors
