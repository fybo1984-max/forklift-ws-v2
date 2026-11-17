#ifndef TJY_FORKLIFT_SENSORS__D435I_PRECISION_OBSERVATION_LIFECYCLE_NODE_HPP_
#define TJY_FORKLIFT_SENSORS__D435I_PRECISION_OBSERVATION_LIFECYCLE_NODE_HPP_

#include <cstdint>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>

#include "tjy_forklift_interfaces/msg/pallet_face_observation.hpp"
#include "tjy_forklift_interfaces/msg/precision_geometry_observation.hpp"
#include "tjy_forklift_sensors/d435i_precision_observation_adapter.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_sensors
{

class D435iPrecisionObservationLifecycleNode final : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit D435iPrecisionObservationLifecycleNode(
    SensorConfiguration sensors,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

protected:
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  void on_pallet_face(
    const tjy_forklift_interfaces::msg::PalletFaceObservation::ConstSharedPtr input);
  void on_freshness_timer();
  void publish_if_changed();
  void clear_runtime() noexcept;

  SensorConfiguration sensors_;
  std::unique_ptr<D435iPrecisionObservationAdapter> adapter_;
  rclcpp_lifecycle::LifecyclePublisher<
    tjy_forklift_interfaces::msg::PrecisionGeometryObservation>::SharedPtr publisher_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::PalletFaceObservation>::SharedPtr
    subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::uint64_t published_revision_{};
  bool admitted_{};
};

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__D435I_PRECISION_OBSERVATION_LIFECYCLE_NODE_HPP_
