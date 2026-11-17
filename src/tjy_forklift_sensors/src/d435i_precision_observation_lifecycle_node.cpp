#include "tjy_forklift_sensors/d435i_precision_observation_lifecycle_node.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <utility>

namespace tjy_forklift_sensors
{

D435iPrecisionObservationLifecycleNode::D435iPrecisionObservationLifecycleNode(
  SensorConfiguration sensors, const rclcpp::NodeOptions & options)
: LifecycleNode("forklift_d435i_precision_observation", options),
  sensors_(std::move(sensors))
{
  // Construction is intentionally inert. Explicit lifecycle configuration is
  // required even for this observation-only ROS boundary.
}

D435iPrecisionObservationLifecycleNode::CallbackReturn
D435iPrecisionObservationLifecycleNode::on_configure(const rclcpp_lifecycle::State &)
{
  try {
    const auto adapter_config = make_d435i_precision_adapter_config(sensors_);
    admitted_ = adapter_config.enabled;
    adapter_ = std::make_unique<D435iPrecisionObservationAdapter>(adapter_config);
    published_revision_ = 0U;
    if (!admitted_) {
      RCLCPP_WARN(
        get_logger(),
        "D435i typed precision adapter remains disabled pending production pipeline and extrinsic review");
      return CallbackReturn::SUCCESS;
    }
    publisher_ = create_publisher<tjy_forklift_interfaces::msg::PrecisionGeometryObservation>(
      sensors_.d435i.precision_observation.output_topic, rclcpp::QoS(1).reliable());
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "D435i precision adapter configure rejected: %s", error.what());
    clear_runtime();
    return CallbackReturn::FAILURE;
  }
}

D435iPrecisionObservationLifecycleNode::CallbackReturn
D435iPrecisionObservationLifecycleNode::on_activate(const rclcpp_lifecycle::State &)
{
  if (!admitted_ || !adapter_ || !publisher_) {
    RCLCPP_ERROR(
      get_logger(),
      "D435i precision observation remains disabled pending production-chain acceptance");
    return CallbackReturn::FAILURE;
  }
  publisher_->on_activate();
  adapter_->set_lifecycle_active(true, D435iPrecisionObservationAdapter::Clock::now());
  publish_if_changed();
  subscription_ = create_subscription<tjy_forklift_interfaces::msg::PalletFaceObservation>(
    sensors_.d435i.precision_observation.input_topic,
    rclcpp::SensorDataQoS().keep_last(1),
    std::bind(
      &D435iPrecisionObservationLifecycleNode::on_pallet_face,
      this, std::placeholders::_1));
  const auto timer_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
    make_d435i_precision_adapter_config(sensors_).source_timeout / 2);
  timer_ = create_wall_timer(
    timer_period,
    std::bind(&D435iPrecisionObservationLifecycleNode::on_freshness_timer, this));
  return CallbackReturn::SUCCESS;
}

D435iPrecisionObservationLifecycleNode::CallbackReturn
D435iPrecisionObservationLifecycleNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  timer_.reset();
  subscription_.reset();
  if (adapter_) {
    adapter_->set_lifecycle_active(false, D435iPrecisionObservationAdapter::Clock::now());
    publish_if_changed();
  }
  if (publisher_ && publisher_->is_activated()) {
    publisher_->on_deactivate();
  }
  return CallbackReturn::SUCCESS;
}

D435iPrecisionObservationLifecycleNode::CallbackReturn
D435iPrecisionObservationLifecycleNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  clear_runtime();
  return CallbackReturn::SUCCESS;
}

D435iPrecisionObservationLifecycleNode::CallbackReturn
D435iPrecisionObservationLifecycleNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  if (adapter_) {
    adapter_->set_lifecycle_active(false, D435iPrecisionObservationAdapter::Clock::now());
    publish_if_changed();
  }
  clear_runtime();
  return CallbackReturn::SUCCESS;
}

void D435iPrecisionObservationLifecycleNode::on_pallet_face(
  const tjy_forklift_interfaces::msg::PalletFaceObservation::ConstSharedPtr input)
{
  if (adapter_ && adapter_->observe(*input, D435iPrecisionObservationAdapter::Clock::now())) {
    publish_if_changed();
  } else {
    // Fault transitions must also be published; consumers may never retain a
    // previous fresh sample after malformed, replayed, or misframed input.
    publish_if_changed();
  }
}

void D435iPrecisionObservationLifecycleNode::on_freshness_timer()
{
  if (adapter_) {
    static_cast<void>(adapter_->tick(D435iPrecisionObservationAdapter::Clock::now()));
    publish_if_changed();
  }
}

void D435iPrecisionObservationLifecycleNode::publish_if_changed()
{
  if (!adapter_ || !publisher_ || !publisher_->is_activated()) {
    return;
  }
  const auto current = adapter_->snapshot();
  if (current.message.observation_revision == published_revision_) {
    return;
  }
  publisher_->publish(current.message);
  published_revision_ = current.message.observation_revision;
}

void D435iPrecisionObservationLifecycleNode::clear_runtime() noexcept
{
  timer_.reset();
  subscription_.reset();
  publisher_.reset();
  adapter_.reset();
  published_revision_ = 0U;
  admitted_ = false;
}

}  // namespace tjy_forklift_sensors
