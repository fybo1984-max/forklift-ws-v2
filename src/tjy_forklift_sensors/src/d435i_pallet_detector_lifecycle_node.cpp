#include "tjy_forklift_sensors/d435i_pallet_detector_lifecycle_node.hpp"

#include <algorithm>
#include <functional>
#include <limits>
#include <stdexcept>
#include <utility>

#include "tjy_forklift_sensors/d435i_pallet_detector.hpp"
#include "tjy_forklift_sensors/d435i_tf_adapter.hpp"
#include "tjy_forklift_sensors/pointcloud2_xyzrgb.hpp"

namespace tjy_forklift_sensors
{
namespace
{

std::int64_t stamp_ns(const builtin_interfaces::msg::Time & stamp) noexcept
{
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) {
    return 0;
  }
  return static_cast<std::int64_t>(stamp.sec) * 1000000000LL +
         static_cast<std::int64_t>(stamp.nanosec);
}

std::uint32_t bounded_count(std::size_t value) noexcept
{
  return static_cast<std::uint32_t>(std::min<std::size_t>(
    value, std::numeric_limits<std::uint32_t>::max()));
}

}  // namespace

D435iPalletDetectorLifecycleNode::D435iPalletDetectorLifecycleNode(
  SensorConfiguration sensors, const rclcpp::NodeOptions & options)
: LifecycleNode("forklift_d435i_pallet_detector", options), sensors_(std::move(sensors))
{
  // Construction opens no camera and creates no subscription. The lifecycle
  // gate and reviewed YAML must both be open before point clouds are consumed.
}

D435iPalletDetectorLifecycleNode::CallbackReturn
D435iPalletDetectorLifecycleNode::on_configure(const rclcpp_lifecycle::State &)
{
  try {
    admitted_ = sensors_.d435i.production_pipeline.enabled &&
      sensors_.d435i.precision_docking_enabled;
    if (!admitted_) {
      RCLCPP_WARN(
        get_logger(),
        "D435i pallet detector remains disabled pending complete production-chain review");
      return CallbackReturn::SUCCESS;
    }
    if (!sensors_.d435i.driver_runtime.enabled ||
      !sensors_.d435i.driver_runtime.pointcloud_enabled)
    {
      throw std::invalid_argument(
              "admitted D435i pallet detector requires the reviewed point-cloud source");
    }
    // 官方realsense2_camera发布optical->d435i_link，V2静态TF发布
    // d435i_link->base_footprint；生产观测只能使用这条完整链。
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(
      *tf_buffer_, this, false);
    publisher_ = create_publisher<tjy_forklift_interfaces::msg::PalletFaceObservation>(
      sensors_.d435i.pallet_detector.output_topic, rclcpp::QoS(1).reliable());
    observation_revision_ = 0U;
    last_source_stamp_ns_ = 0;
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "D435i pallet detector configure rejected: %s", error.what());
    clear_runtime();
    return CallbackReturn::FAILURE;
  }
}

D435iPalletDetectorLifecycleNode::CallbackReturn
D435iPalletDetectorLifecycleNode::on_activate(const rclcpp_lifecycle::State &)
{
  if (!admitted_ || !publisher_ || !tf_buffer_ || !tf_listener_) {
    RCLCPP_ERROR(get_logger(), "D435i pallet detector activation is not admitted");
    return CallbackReturn::FAILURE;
  }
  publisher_->on_activate();
  subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    sensors_.d435i.pointcloud_topic, rclcpp::SensorDataQoS().keep_last(1),
    std::bind(
      &D435iPalletDetectorLifecycleNode::on_cloud, this, std::placeholders::_1));
  return CallbackReturn::SUCCESS;
}

D435iPalletDetectorLifecycleNode::CallbackReturn
D435iPalletDetectorLifecycleNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  subscription_.reset();
  if (publisher_ && publisher_->is_activated()) {
    publisher_->on_deactivate();
  }
  last_source_stamp_ns_ = 0;
  return CallbackReturn::SUCCESS;
}

D435iPalletDetectorLifecycleNode::CallbackReturn
D435iPalletDetectorLifecycleNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  clear_runtime();
  return CallbackReturn::SUCCESS;
}

D435iPalletDetectorLifecycleNode::CallbackReturn
D435iPalletDetectorLifecycleNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  clear_runtime();
  return CallbackReturn::SUCCESS;
}

void D435iPalletDetectorLifecycleNode::on_cloud(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud)
{
  if (!publisher_ || !publisher_->is_activated()) {
    return;
  }
  if (cloud->header.frame_id != sensors_.d435i.pallet_detector.input_frame_id) {
    publish_invalid(cloud->header, "D435i point cloud frame mismatch");
    return;
  }
  const auto source_stamp = stamp_ns(cloud->header.stamp);
  if (source_stamp <= 0 || source_stamp <= last_source_stamp_ns_) {
    publish_invalid(cloud->header, "D435i point cloud stamp did not advance");
    return;
  }
  last_source_stamp_ns_ = source_stamp;

  try {
    const auto points = pointcloud2_to_xyzrgb(
      *cloud, sensors_.d435i.pallet_detector.maximum_input_points);
    // 使用点云源时间，禁止用latest TF掩盖安装变换或时间链错误。
    // 回调线程内禁止等待TF：静态链尚未进入缓存时，本帧直接输出invalid，
    // 下一帧再试。直接调用BufferCore的无等待接口还能避开Humble包装层把
    // 0秒查询误报成“需要独立线程”，否则30 Hz点云会形成无界错误日志。
    const auto transform = static_cast<const tf2::BufferCore &>(*tf_buffer_).lookupTransform(
      sensors_.d435i.pallet_detector.output_frame_id,
      sensors_.d435i.pallet_detector.input_frame_id,
      tf2_ros::fromRclcpp(rclcpp::Time(cloud->header.stamp)));
    const auto result = detect_dominant_blue_pallet(
      points, sensors_.d435i.pallet_detector,
      make_d435i_frame_transform(
        transform, sensors_.d435i.pallet_detector.output_frame_id,
        sensors_.d435i.pallet_detector.input_frame_id));
    if (!advance_revision()) {
      return;
    }
    tjy_forklift_interfaces::msg::PalletFaceObservation output;
    output.header = cloud->header;
    output.header.frame_id = sensors_.d435i.pallet_detector.output_frame_id;
    output.observation_revision = observation_revision_;
    output.input_points = bounded_count(result.quality.input_points);
    output.dominant_blue_points = bounded_count(result.quality.dominant_blue_points);
    output.sampled_lateral_bins = bounded_count(result.quality.sampled_lateral_bins);
    output.inlier_lateral_bins = bounded_count(result.quality.inlier_lateral_bins);
    output.plane_points = bounded_count(result.quality.plane_points);
    output.visible_width_m = result.quality.visible_width_m;
    output.residual_std_m = result.quality.residual_std_m;
    output.valid = result.accepted();
    output.status_detail = pallet_detection_status_name(result.status);
    if (result.accepted()) {
      output.longitudinal_m = result.observation.longitudinal_m;
      output.lateral_m = result.observation.lateral_m;
      output.yaw_rad = result.observation.yaw_rad;
    }
    publisher_->publish(output);
  } catch (const std::exception & error) {
    publish_invalid(cloud->header, error.what());
  }
}

void D435iPalletDetectorLifecycleNode::publish_invalid(
  const std_msgs::msg::Header & source_header, const char * detail)
{
  if (!publisher_ || !publisher_->is_activated() || !advance_revision()) {
    return;
  }
  tjy_forklift_interfaces::msg::PalletFaceObservation output;
  output.header = source_header;
  output.header.frame_id = sensors_.d435i.pallet_detector.output_frame_id;
  output.observation_revision = observation_revision_;
  output.valid = false;
  output.status_detail = detail;
  publisher_->publish(output);
}

bool D435iPalletDetectorLifecycleNode::advance_revision() noexcept
{
  if (observation_revision_ == std::numeric_limits<std::uint64_t>::max()) {
    subscription_.reset();
    RCLCPP_ERROR(
      get_logger(),
      "D435i pallet observation revision exhausted; input remains stopped");
    return false;
  }
  ++observation_revision_;
  return true;
}

void D435iPalletDetectorLifecycleNode::clear_runtime() noexcept
{
  subscription_.reset();
  publisher_.reset();
  tf_listener_.reset();
  tf_buffer_.reset();
  observation_revision_ = 0U;
  last_source_stamp_ns_ = 0;
  admitted_ = false;
}

}  // namespace tjy_forklift_sensors
