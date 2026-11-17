#ifndef TJY_FORKLIFT_NAVIGATION__CONTROL_ODOMETRY_LIFECYCLE_NODE_HPP_
#define TJY_FORKLIFT_NAVIGATION__CONTROL_ODOMETRY_LIFECYCLE_NODE_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_interfaces/msg/hardware_feedback.hpp"
#include "tjy_forklift_interfaces/msg/navigation_odometry_status.hpp"
#include "tjy_forklift_navigation/control_odometry_adapter.hpp"

namespace tjy_forklift_navigation
{

struct ControlOdometryNodeConfig
{
  std::string hardware_feedback_topic;
  std::string odometry_topic;
  std::string status_topic;
  std::string odom_frame;
  std::string base_frame;
  std::chrono::nanoseconds status_publish_period{};
  std::chrono::nanoseconds transform_maximum_age{};
  ControlOdometryConfig adapter;
};

// Owns the bounded publication state between owner feedback and Cartographer TF.
// It keeps at most one sample, never admits a sample
// from before lifecycle activation, and makes each feedback revision
// publishable at most once. Units and frames remain in the contained typed
// feedback/decision objects; this class performs no ROS, TF or I/O operation.
class ControlOdometryPublicationGate final
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;

  struct PendingSample
  {
    tjy_forklift_interfaces::msg::HardwareFeedback feedback;
    ControlOdometryDecision decision;
    TimePoint received_at{};
  };

  explicit ControlOdometryPublicationGate(std::chrono::nanoseconds timeout);

  void activate(std::uint64_t feedback_revision_floor) noexcept;
  void deactivate() noexcept;
  void clear_pending() noexcept;
  bool offer(
    const tjy_forklift_interfaces::msg::HardwareFeedback & feedback,
    const ControlOdometryDecision & decision, TimePoint received_at) noexcept;
  const PendingSample * pending(TimePoint now) noexcept;
  bool mark_published(std::uint64_t feedback_revision, TimePoint published_at) noexcept;
  bool received_after_activation() const noexcept;
  bool publication_fresh(TimePoint now) const noexcept;
  bool fault_latched() const noexcept;
  std::uint64_t last_published_feedback_revision() const noexcept;

private:
  std::chrono::nanoseconds timeout_{};
  std::optional<PendingSample> pending_;
  std::optional<TimePoint> last_publication_at_;
  std::optional<TimePoint> last_time_;
  std::uint64_t activation_floor_{};
  std::uint64_t last_published_revision_{};
  bool active_{false};
  bool received_after_activation_{false};
  bool fault_latched_{false};
};

ControlOdometryNodeConfig make_control_odometry_node_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission);

nav_msgs::msg::Odometry encode_control_odometry(
  const ControlOdometryDecision & decision,
  const geometry_msgs::msg::TransformStamped & odom_to_base,
  const builtin_interfaces::msg::Time & odometry_stamp,
  const ControlOdometryNodeConfig & config);

// Library-only Phase 5 boundary. It reads the sole owner's decoded feedback
// and Cartographer-owned TF, publishes a dedicated Nav2 Odometry topic, and
// never broadcasts TF, integrates pose, opens CAN or publishes vehicle intent.
class ControlOdometryLifecycleNode final : public rclcpp_lifecycle::LifecycleNode
{
public:
  ControlOdometryLifecycleNode(
    tjy_forklift_config::VehicleConfiguration vehicle,
    tjy_forklift_config::MissionConfiguration mission,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

protected:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & state) override;

private:
  void feedback_callback(
    const tjy_forklift_interfaces::msg::HardwareFeedback & message) noexcept;
  void status_heartbeat() noexcept;
  bool try_publish_pending_locked(std::chrono::steady_clock::time_point now) noexcept;
  bool odometry_fresh_locked(std::chrono::steady_clock::time_point now) const noexcept;
  void publish_status_locked(
    const ControlOdometryDecision & decision, std::uint32_t additional_reasons);
  void reset_ros_resources_locked() noexcept;

  const ControlOdometryNodeConfig config_;
  ControlOdometryAdapter adapter_;
  ControlOdometryPublicationGate publication_gate_;
  std::mutex mutex_;
  tf2_ros::Buffer tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr
    odometry_publisher_;
  rclcpp::Publisher<
    tjy_forklift_interfaces::msg::NavigationOdometryStatus>::SharedPtr status_publisher_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::HardwareFeedback>::SharedPtr
    feedback_subscription_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  std::optional<tjy_forklift_interfaces::msg::NavigationOdometryStatus> last_status_;
  bool configured_{false};
  bool lifecycle_active_{false};
  bool runtime_fault_latched_{false};
  std::uint64_t last_feedback_callback_revision_{};
  std::uint64_t status_revision_{};
};

}  // namespace tjy_forklift_navigation

#endif  // TJY_FORKLIFT_NAVIGATION__CONTROL_ODOMETRY_LIFECYCLE_NODE_HPP_
