#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_bringup/simple_task_executor.hpp"
#include "tjy_forklift_bringup/simple_task_plan.hpp"
#include "tjy_forklift_bringup/simple_task_node.hpp"
#include "tjy_forklift_docking/constrained_retreat_executor.hpp"
#include "tjy_forklift_docking/docking_task_profile.hpp"
#include "tjy_forklift_docking/insertion_evidence_fusion.hpp"
#include "tjy_forklift_docking/precision_dock_motion_controller.hpp"
#include "tjy_forklift_docking/precision_observation_identity_binder.hpp"
#include "tjy_forklift_docking/station_pivot_controller.hpp"
#include "tjy_forklift_hardware/can_owner_set_fork_height_backend.hpp"
#include "tjy_forklift_hardware/hardware_runtime_config.hpp"
#include "tjy_forklift_hardware/set_fork_height_action_runtime.hpp"
#include "tjy_forklift_interfaces/msg/control_authority.hpp"
#include "tjy_forklift_interfaces/msg/hardware_feedback.hpp"
#include "tjy_forklift_interfaces/msg/localization_quality.hpp"
#include "tjy_forklift_interfaces/msg/mission_keepout_state.hpp"
#include "tjy_forklift_interfaces/msg/mission_load_state.hpp"
#include "tjy_forklift_interfaces/msg/precision_geometry_observation.hpp"
#include "tjy_forklift_interfaces/msg/safety_gate.hpp"
#include "tjy_forklift_interfaces/msg/vehicle_intent.hpp"
#include "tjy_forklift_mission/mission_snapshot_store.hpp"

namespace
{

using Navigate = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<Navigate>;
using HardwareFeedback = tjy_forklift_interfaces::msg::HardwareFeedback;
using PivotController = tjy_forklift_docking::StationPivotController;
using PrecisionController = tjy_forklift_docking::PrecisionDockMotionController;
using PrecisionBinder = tjy_forklift_docking::PrecisionObservationIdentityBinder;
using InsertionEvidence = tjy_forklift_docking::InsertionEvidenceFusion;
using RetreatExecutor = tjy_forklift_docking::ConstrainedRetreatExecutor;
using RetreatState = tjy_forklift_docking::ConstrainedRetreatState;
using ForkHeightRuntime = tjy_forklift_hardware::SetForkHeightActionRuntime;
using ForkHeightState = tjy_forklift_hardware::SetForkHeightServerState;
using TaskAction = tjy_forklift_bringup::SimpleTaskAction;
using TaskCommand = tjy_forklift_bringup::SimpleTaskCommand;

const char * authority_name(std::uint8_t authority) noexcept
{
  if (authority == HardwareFeedback::AUTHORITY_NONE) {return "PARK";}
  if (authority == HardwareFeedback::AUTHORITY_NAVIGATION) {return "Nav2";}
  if (authority == HardwareFeedback::AUTHORITY_DOCKING) {return "Docking";}
  if (authority == HardwareFeedback::AUTHORITY_FORK_HEIGHT) {return "货叉升降";}
  return "未知";
}

class SimplePreDockTask final : public rclcpp::Node
{
public:
  SimplePreDockTask(
    tjy_forklift_config::RuntimeConfiguration runtime,
    tjy_forklift_sensors::SensorConfiguration sensors,
    tjy_forklift_mission::MissionSnapshot task_snapshot,
    std::shared_ptr<tjy_forklift_hardware::CanOwnerLifecycleNode> owner,
    std::optional<tjy_forklift_bringup::ReviewedPickupRetreat> reviewed,
    std::optional<tjy_forklift_bringup::ReviewedCarriedPallet> carried_seed,
    std::optional<tjy_forklift_bringup::ReviewedWithdrawal> withdrawal_review)
  : Node("forklift_simple_task"), runtime_(std::move(runtime)),
    sensors_(std::move(sensors)),
    owner_(std::move(owner)),
    reviewed_pickup_retreat_(std::move(reviewed)),
    reviewed_withdrawal_(std::move(withdrawal_review)),
    task_executor_(runtime_, task_snapshot, reviewed_pickup_retreat_, carried_seed,
      reviewed_withdrawal_),
    snapshot_store_(runtime_.mission.runtime.snapshot_path),
    tf_buffer_(get_clock()), tf_listener_(tf_buffer_),
    pivot_controller_(tjy_forklift_docking::make_station_pivot_config(
        runtime_.vehicle, runtime_.mission)),
    precision_binder_(tjy_forklift_docking::make_precision_observation_binding_config(
        runtime_.mission, sensors_)),
    precision_controller_(tjy_forklift_docking::make_precision_dock_motion_config(
        runtime_.vehicle, runtime_.mission, sensors_)),
    insertion_evidence_(tjy_forklift_docking::make_insertion_evidence_config(
        runtime_.vehicle, runtime_.mission, sensors_)),
    retreat_executor_(runtime_.vehicle, runtime_.mission),
    fork_height_backend_(
      std::make_shared<tjy_forklift_hardware::CanOwnerSetForkHeightBackend>(owner_)),
    fork_height_runtime_(
      tjy_forklift_hardware::make_hardware_runtime_config(runtime_.vehicle), true,
      fork_height_backend_)
  {
    if (!owner_) {
      throw std::invalid_argument("简单任务必须与唯一双PCAN Owner同进程组合");
    }
    last_saved_mission_revision_ = task_snapshot.revision;
    const auto reliable = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    authority_publisher_ = create_publisher<
      tjy_forklift_interfaces::msg::ControlAuthority>(
      runtime_.vehicle.can.owner_ros.control_authority_topic, reliable);
    load_publisher_ = create_publisher<
      tjy_forklift_interfaces::msg::MissionLoadState>(
      runtime_.vehicle.can.owner_ros.mission_load_state_topic, reliable);
    // 固定接口后缀，前缀来自vehicle.yaml；不新增节点或另一套托盘估计器。
    target_publisher_ = create_publisher<tjy_forklift_interfaces::msg::PalletTargetEvidence>(
      runtime_.vehicle.can.owner_ros.mission_load_state_topic + "/pallet_target", reliable);
    keepout_publisher_ = create_publisher<
      tjy_forklift_interfaces::msg::MissionKeepoutState>(
      runtime_.mission.navigation.keepout.state_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    intent_publisher_ = create_publisher<
      tjy_forklift_interfaces::msg::VehicleIntent>(
      runtime_.vehicle.can.owner_ros.vehicle_intent_topic, reliable);
    feedback_subscription_ = create_subscription<HardwareFeedback>(
      runtime_.vehicle.can.owner_ros.hardware_feedback_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
      [this](const HardwareFeedback::ConstSharedPtr message) {
        if (message) {feedback_callback(*message);}
      });
    safety_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::SafetyGate>(
      runtime_.vehicle.can.owner_ros.safety_gate_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
      [this](const tjy_forklift_interfaces::msg::SafetyGate::ConstSharedPtr message) {
        if (message) {
          static_cast<void>(pivot_controller_.observe_safety_gate(
              *message, PivotController::Clock::now()));
          static_cast<void>(precision_controller_.observe_safety_gate(
              *message, PrecisionController::Clock::now()));
          static_cast<void>(retreat_executor_.observe_safety_gate(
              *message, RetreatExecutor::Clock::now()));
        }
      });
    precision_observation_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::PrecisionGeometryObservation>(
      sensors_.d435i.precision_observation.output_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
      [this](
        const tjy_forklift_interfaces::msg::PrecisionGeometryObservation::ConstSharedPtr message)
      {
        if (!message) {return;}
        const auto time = PrecisionBinder::Clock::now();
        static_cast<void>(precision_binder_.observe(*message, time));
        const auto bound = precision_binder_.snapshot();
        if (bound.message.valid) {
          static_cast<void>(precision_controller_.observe_geometry(
              bound.message, PrecisionController::Clock::now()));
          if (fork_motion_active()) {
            static_cast<void>(insertion_evidence_.observe_geometry(
                bound.message, InsertionEvidence::Clock::now()));
          }
        }
      });
    control_odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      runtime_.mission.navigation.runtime.odometry_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
      [this](const nav_msgs::msg::Odometry::ConstSharedPtr message) {
        if (message && fork_motion_active()) {
          static_cast<void>(insertion_evidence_.observe_control_odometry(
              *message, InsertionEvidence::Clock::now()));
        }
      });
    localization_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::LocalizationQuality>(
      runtime_.mission.localization.quality_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
      [this](
        const tjy_forklift_interfaces::msg::LocalizationQuality::ConstSharedPtr message)
      {
        if (message) {
          static_cast<void>(pivot_controller_.observe_localization(
              *message, PivotController::Clock::now()));
          static_cast<void>(retreat_executor_.observe_localization_quality(
              *message, RetreatExecutor::Clock::now()));
        }
      });
    pose_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      runtime_.mission.localization.tracked_pose_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
      [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
        if (message) {
          try {
            // Cartographer的/tracked_pose表示H30跟踪点；Nav2和Pivot轴心都以
            // base_footprint（有效固定轮轴中心）为车辆参考点。直接混用会把
            // IMU安装外参误判成车辆未到轴心，因此统一读取同一map TF中的车体位姿。
            const auto transform = tf_buffer_.lookupTransform(
              runtime_.mission.frame_id, runtime_.vehicle.base_frame,
              tf2::TimePointZero);
            geometry_msgs::msg::PoseStamped base_pose;
            base_pose.header = transform.header;
            base_pose.pose.position.x = transform.transform.translation.x;
            base_pose.pose.position.y = transform.transform.translation.y;
            base_pose.pose.position.z = transform.transform.translation.z;
            base_pose.pose.orientation = transform.transform.rotation;
            static_cast<void>(pivot_controller_.observe_pose(
                base_pose, PivotController::Clock::now()));
            // Returning a raised pallet retraces the admitted physical line in
            // continuous odom. Global map corrections remain Nav2's concern.
            const auto retreat_transform = retreat_executor_.tracking_frame() ==
              runtime_.mission.frame_id ? transform : tf_buffer_.lookupTransform(
              retreat_executor_.tracking_frame(), runtime_.vehicle.base_frame,
              tf2::TimePointZero);
            const double retreat_age =
              (now() - rclcpp::Time(retreat_transform.header.stamp)).seconds();
            if (retreat_age >= 0.0 &&
              retreat_age < runtime_.mission.localization.tracked_pose_timeout_s)
            {
              geometry_msgs::msg::PoseStamped retreat_pose;
              retreat_pose.header = retreat_transform.header;
              retreat_pose.pose.position.x = retreat_transform.transform.translation.x;
              retreat_pose.pose.position.y = retreat_transform.transform.translation.y;
              retreat_pose.pose.position.z = retreat_transform.transform.translation.z;
              retreat_pose.pose.orientation = retreat_transform.transform.rotation;
              static_cast<void>(retreat_executor_.observe_tracked_pose(
                  retreat_pose, RetreatExecutor::Clock::now()));
            }
            if (task_executor_.current_plan().requires_pivot()) {
              const auto & axis = task_executor_.current_plan().navigation_pose;
              navigation_axis_arrived_ = std::hypot(
                base_pose.pose.position.x - axis.x_m,
                base_pose.pose.position.y - axis.y_m) <=
                (task_executor_.current_plan().final_parking.has_value() ?
                runtime_.mission.navigation.nav2.parking_handoff_xy_tolerance_m :
                runtime_.mission.acceptance.pickup_arrival_axis_tolerance_m);
            }
          } catch (const tf2::TransformException & error) {
            navigation_axis_arrived_ = false;
            RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 2000,
              "等待map到base_footprint最新完整位姿，保持PARK：%s", error.what());
          }
        }
      });
    navigation_client_ = rclcpp_action::create_client<Navigate>(
      this, runtime_.mission.navigation.navigate_to_pose_action);
    navigation_state_client_ = create_client<lifecycle_msgs::srv::GetState>(
      "/bt_navigator/get_state");

    const double heartbeat_seconds = std::min(
      runtime_.vehicle.can.safety_gate_timeout_s,
      runtime_.mission.navigation.keepout.state_timeout_s) / 2.0;
    timer_ = create_wall_timer(
      std::min(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::duration<double>(heartbeat_seconds)),
        std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::duration<double>(
            runtime_.mission.docking_runtime.precision_intent_publish_period_s))),
      [this]() {tick();});
    if (!pivot_controller_.set_lifecycle_active(true, PivotController::Clock::now())) {
      throw std::runtime_error("现有StationPivot控制器无法激活");
    }
    if (!precision_binder_.set_lifecycle_active(true, PrecisionBinder::Clock::now()) ||
      !precision_controller_.activate(PrecisionController::Clock::now()))
    {
      throw std::runtime_error("D435i精靠原语无法激活");
    }
    if (!insertion_evidence_.set_lifecycle_active(
        true, InsertionEvidence::Clock::now()))
    {
      throw std::runtime_error("插叉三重证据原语无法激活");
    }
    const auto restored = task_executor_.snapshot();
    if (restored.action_progress == 6U && reviewed_withdrawal_.has_value()) {
      // Full withdrawal was already committed. Never reuse this review for a
      // later pallet, and resume only the existing retreat action.
      reviewed_withdrawal_.reset();
    }
    if (restored.load_state == tjy_forklift_mission::MissionLoadState::kLoaded &&
      !restored.carried_pallet_geometry.has_value() &&
      restored.state == tjy_forklift_mission::MissionState::kAwaitingCompletion)
    {
      static_cast<void>(task_executor_.require_manual_review(
          tjy_forklift_mission::RecoveryBoundary::kInternalFault));
      RCLCPP_ERROR(get_logger(),
        "旧载货快照缺少托盘几何；保持PARK，需用当前物理复核证据补全");
    }
    if (restored.carried_pallet_geometry.has_value()) {
      const auto & geometry = *restored.carried_pallet_geometry;
      geometry_msgs::msg::Pose2D face;
      face.x = geometry.face_x_m;
      face.y = geometry.face_y_m;
      face.theta = geometry.face_yaw_rad;
      if (!insertion_evidence_.restore_carried_target(
          restored.task_epoch, geometry.insertion_action_token, face))
      {
        throw std::runtime_error("持久或已复核托盘几何不能恢复到原融合模块");
      }
    }
    if (!retreat_executor_.activate(RetreatExecutor::Clock::now())) {
      throw std::runtime_error("直线退离原语无法激活");
    }
    if (!fork_height_runtime_.set_lifecycle_active(true, ForkHeightRuntime::Clock::now())) {
      throw std::runtime_error("同进程货叉升降原语无法激活");
    }
    // No task or Owner executor is spinning during construction. Commit only
    // after every recovery input is validated, before any intent can be emitted.
    static_cast<void>(persist_mission_snapshot());
    const auto & alignment = task_executor_.current_plan().navigation_pose;
    const auto step = current_step();
    const auto mission = task_executor_.snapshot();
    RCLCPP_INFO(
      get_logger(),
      "简单任务已装载：步骤%zu，目标%u号，导航点(%.3f, %.3f, %.3f rad)%s",
      mission.current_step, step.station_id,
      alignment.x_m, alignment.y_m, alignment.yaw_rad,
      task_executor_.current_plan().requires_pivot() ?
      "，随后执行通用Pivot" : "，到达后持续PARK");
  }

private:
  bool fork_motion_active() const noexcept
  {
    const auto action = task_executor_.current_command().action;
    return insertion_goal_.has_value() &&
           (action == TaskAction::kInsertForks ||
           action == TaskAction::kWithdrawForks);
  }

  tjy_forklift_mission::MissionStep current_step() const
  {
    const auto decision = task_executor_.decision();
    return {decision.station_id, decision.operation};
  }

  void feedback_callback(const HardwareFeedback & message)
  {
    static_cast<void>(pivot_controller_.observe_owner_feedback(
        message, PivotController::Clock::now()));
    static_cast<void>(precision_controller_.observe_owner_feedback(
        message, PrecisionController::Clock::now()));
    static_cast<void>(retreat_executor_.observe_owner_feedback(
        message, RetreatExecutor::Clock::now()));
    if (fork_motion_active()) {
      // 证据模块自己同时核对反馈和健康revision。这里不能只按feedback_revision
      // 预过滤，否则同一测量帧的健康恢复会被吞掉，动作会永久停在PARK。
      static_cast<void>(insertion_evidence_.observe_owner_feedback(
          message, InsertionEvidence::Clock::now()));
    }
    if (!message.authority_ack_valid || message.accepted_authority_epoch == 0U) {
      return;
    }
    latest_owner_authority_epoch_ = std::max(
      latest_owner_authority_epoch_, message.accepted_authority_epoch);
    if (requested_authority_epoch_ == 0U ||
      message.accepted_authority_epoch > requested_authority_epoch_)
    {
      if (message.accepted_authority_epoch ==
        std::numeric_limits<std::uint64_t>::max())
      {
        RCLCPP_ERROR(get_logger(), "Owner authority epoch已耗尽，保持PARK");
        epoch_exhausted_ = true;
        return;
      }
      requested_authority_epoch_ = message.accepted_authority_epoch + 1U;
      authority_granted_ = false;
    }
    if (message.accepted_authority_epoch == requested_authority_epoch_ &&
      message.accepted_authority == desired_authority_)
    {
      if (!authority_granted_) {
        RCLCPP_INFO(
          get_logger(), "唯一Owner已授予%s控制权", authority_name(desired_authority_));
      }
      authority_granted_ = true;
    }
  }

  void publish_runtime_facts()
  {
    const auto stamp = now();
    const auto mission_snapshot = task_executor_.snapshot();
    tjy_forklift_interfaces::msg::MissionLoadState load;
    load.header.stamp = stamp;
    load.header.frame_id = runtime_.vehicle.base_frame;
    load.task_epoch = mission_snapshot.task_epoch;
    load.mission_revision = mission_snapshot.revision;
    load.load_state = mission_snapshot.load_state ==
      tjy_forklift_mission::MissionLoadState::kLoaded ? load.LOAD_LOADED : load.LOAD_EMPTY;
    load.station_id = current_step().station_id;
    // 普通导航阶段不得把地图上的托盘当作可忽略障碍；到达1号外侧
    // 转向点后才声明当前实体是取货目标，使Safety仅排除D435i新鲜
    // 确认的目标托盘。相机观测失效时过滤自动撤销并继续PARK。
    if (task_executor_.current_command().action == TaskAction::kNavigate ||
      current_step().operation ==
      tjy_forklift_mission::MissionOperation::kNavigate)
    {
      load.operation = load.OPERATION_NAVIGATE;
    } else if (current_step().operation == tjy_forklift_mission::MissionOperation::kPickup) {
      load.operation = load.OPERATION_PICKUP;
    } else {
      load.operation = load.OPERATION_DROPOFF;
    }
    load_publisher_->publish(load);

    tjy_forklift_interfaces::msg::MissionKeepoutState keepout;
    keepout.header.stamp = stamp;
    keepout.header.frame_id = runtime_.mission.frame_id;
    keepout.task_epoch = mission_snapshot.task_epoch;
    keepout.mission_revision = mission_snapshot.revision;
    const auto mission_decision = task_executor_.decision();
    keepout.station_1_pickup_reserved = mission_decision.operation ==
      tjy_forklift_mission::MissionOperation::kPickup;
    keepout.station_2_occupied = mission_decision.station_2_keepout_active;
    keepout.station_3_occupied = mission_decision.station_3_keepout_active;
    keepout_publisher_->publish(keepout);
  }

  void publish_desired_authority()
  {
    if (requested_authority_epoch_ == 0U || epoch_exhausted_) {
      return;
    }
    tjy_forklift_interfaces::msg::ControlAuthority authority;
    authority.header.stamp = now();
    authority.authority = desired_authority_;
    authority.epoch = requested_authority_epoch_;
    authority_publisher_->publish(authority);
  }

  std::optional<tjy_forklift_config::Pose2d> latest_map_pose()
  {
    try {
      const auto transform = tf_buffer_.lookupTransform(
        runtime_.mission.frame_id, runtime_.vehicle.base_frame, tf2::TimePointZero);
      const double age = (now() - rclcpp::Time(transform.header.stamp)).seconds();
      const auto & q = transform.transform.rotation;
      const tjy_forklift_config::Pose2d measured{
        transform.transform.translation.x, transform.transform.translation.y,
        std::atan2(2.0 * (q.w * q.z + q.x * q.y),
          1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
      return tjy_forklift_bringup::fresh_map_pose(runtime_.mission, measured, age);
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  bool begin_pivot(const TaskCommand & command)
  {
    tjy_forklift_config::Pose2d axis;
    double target_yaw = 0.0;
    std::string station_name;
    if (command.action == TaskAction::kStationPivot &&
      task_executor_.current_plan().docking.has_value())
    {
      const auto & profile = *task_executor_.current_plan().docking;
      axis = profile.navigation_alignment_pose;
      target_yaw = profile.nominal_dock_pose.yaw_rad;
      station_name = profile.station_name;
    } else if (task_executor_.current_plan().final_parking.has_value() &&
      command.action == TaskAction::kFinalReversePivot)
    {
      const auto measured = latest_map_pose();
      const auto parking = measured.has_value() ?
        tjy_forklift_bringup::make_live_final_parking_plan(runtime_.mission, *measured) :
        std::nullopt;
      if (!parking.has_value()) {return false;}
      axis = parking->approach_pose;
      target_yaw = parking->reverse_start_pose.yaw_rad;
      station_name = "station_4";
    } else if (task_executor_.current_plan().final_parking.has_value() &&
      command.action == TaskAction::kFinalHeadingPivot)
    {
      const auto & parking = *task_executor_.current_plan().final_parking;
      axis = parking.final_pose;
      target_yaw = parking.final_pose.yaw_rad;
      station_name = "station_4";
    } else {
      return false;
    }
    const tjy_forklift_docking::StationPivotGoal goal{
      command.task_epoch, command.action_token, requested_authority_epoch_,
      station_name, axis.x_m, axis.y_m, target_yaw};
    if (!pivot_controller_.start(goal, PivotController::Clock::now()))
    {
      RCLCPP_ERROR(get_logger(), "StationPivot任务无法建立；保持PARK");
      return false;
    }
    pivot_goal_ = goal;
    RCLCPP_INFO(
      get_logger(),
      "开始%u号通用Pivot：轴心(%.3f, %.3f)，目标航向%.3f rad",
      current_step().station_id, axis.x_m, axis.y_m,
      target_yaw);
    return true;
  }

  void tick_pivot(const TaskCommand & command)
  {
    const auto snapshot = pivot_controller_.tick(PivotController::Clock::now());
    if (snapshot.intent.has_value()) {
      intent_publisher_->publish(*snapshot.intent);
    }
    if (snapshot.state != last_pivot_state_) {
      last_pivot_state_ = snapshot.state;
      RCLCPP_INFO(
        get_logger(), "StationPivot: %s（%s，轴心偏差%.3f m，航向误差%.3f rad）",
        tjy_forklift_docking::to_string(snapshot.state), snapshot.detail.c_str(),
        snapshot.axis_displacement_m, snapshot.yaw_error_rad);
    }
    if (snapshot.terminal && snapshot.success && !snapshot.alignment_retry_required) {
      bool refresh_parking_bearing = false;
      if (command.action == TaskAction::kFinalHeadingPivot) {
        const auto measured = latest_map_pose();
        if (!measured.has_value()) {return;}
        if (!tjy_forklift_bringup::final_parking_pose_accepted(runtime_.mission, *measured)) {
          require_task_review(tjy_forklift_mission::RecoveryBoundary::kInternalFault);
          RCLCPP_ERROR(get_logger(),
            "最终停车位姿超出4号验收范围，保持PARK，任务保留在车头调整检查点");
          return;
        }
      }
      if (command.action == TaskAction::kFinalReversePivot) {
        const auto measured = latest_map_pose();
        if (!measured.has_value()) {return;}
        const auto parking = tjy_forklift_bringup::make_live_final_parking_plan(
          runtime_.mission, *measured);
        if (!parking.has_value()) {
          require_task_review(tjy_forklift_mission::RecoveryBoundary::kInternalFault);
          return;
        }
        const double distance = std::hypot(
          measured->x_m - parking->final_pose.x_m,
          measured->y_m - parking->final_pose.y_m);
        const double error = std::remainder(
          parking->reverse_start_pose.yaw_rad - measured->yaw_rad, 2.0 * std::acos(-1.0));
        // The reverse line starts at this measured position, with zero cross
        // track error. Its closed-loop steering corrects the admitted heading
        // error. Projecting that error over the full line assumes zero steering
        // and incorrectly rejects a valid Pivot/straight-controller handoff.
        refresh_parking_bearing = distance > runtime_.mission.navigation.nav2.goal_xy_tolerance_m &&
          std::abs(error) > runtime_.mission.acceptance.placement_yaw_tolerance_rad;
      }
      if (!pivot_goal_.has_value() ||
        !pivot_controller_.release_goal(
          pivot_goal_->mission_epoch, pivot_goal_->action_token,
          PivotController::Clock::now()))
      {
        require_task_review(tjy_forklift_mission::RecoveryBoundary::kInternalFault);
        RCLCPP_ERROR(get_logger(), "Pivot完成身份无法释放；持续PARK");
        return;
      }
      pivot_goal_.reset();
      if (refresh_parking_bearing) {
        if (final_reverse_alignment_corrections_ >=
          runtime_.mission.acceptance.station4_max_alignment_corrections)
        {
          require_task_review(tjy_forklift_mission::RecoveryBoundary::kInternalFault);
          RCLCPP_ERROR(get_logger(), "停车倒车航向复核仍超出直线走廊；持续PARK");
          return;
        }
        ++final_reverse_alignment_corrections_;
        // start() restarts the primitive's intent sequence at one. Reuse the
        // existing stationary authority handoff before that new sequence.
        authority_action_token_ = 0U;
        authority_granted_ = false;
        RCLCPP_INFO(get_logger(), "已停稳回中，按实测位置复核一次停车倒车航向");
        return;
      }
      RCLCPP_INFO(
        get_logger(), "%u号Pivot完成，舵轮已回中",
        current_step().station_id);
      static_cast<void>(complete_action(command.action, command.action_token));
    } else if (snapshot.alignment_retry_required) {
      if (!pivot_goal_.has_value() ||
        !pivot_controller_.release_goal(
          pivot_goal_->mission_epoch, pivot_goal_->action_token,
          PivotController::Clock::now()))
      {
        require_task_review(tjy_forklift_mission::RecoveryBoundary::kInternalFault);
        RCLCPP_ERROR(get_logger(), "Pivot重新对齐前无法释放已停车回中的身份；持续PARK");
        return;
      }
      pivot_goal_.reset();
      if (command.action == TaskAction::kStationPivot ||
        command.action == TaskAction::kFinalReversePivot)
      {
        static_cast<void>(return_to_alignment(command.action, command.action_token));
      } else {
        // 已倒入4号最终点后不再自动返回外侧点；避免把完成的倒车段盲目重放。
        require_task_review(tjy_forklift_mission::RecoveryBoundary::kInternalFault);
        RCLCPP_ERROR(get_logger(), "4号最终车头调正超出Pivot轴心范围；持续PARK等待复核");
      }
      return;
    }
  }

  bool begin_precision_approach(const TaskCommand & command)
  {
    if (!task_executor_.current_plan().docking.has_value()) {
      return false;
    }
    tjy_forklift_docking::DockingDecision decision;
    decision.phase = tjy_forklift_docking::DockingPhase::kPrecisionApproach;
    decision.action = tjy_forklift_docking::DockingAction::kPrecisionApproach;
    decision.mission_epoch = command.task_epoch;
    decision.revision = task_executor_.snapshot().revision;
    decision.action_token = command.action_token;
    const auto goal = tjy_forklift_docking::make_precision_goal(
      *task_executor_.current_plan().docking, decision, runtime_.vehicle, runtime_.mission);
    const auto now = PrecisionController::Clock::now();
    if (!precision_binder_.bind_active_goal(decision, goal, now)) {
      return false;
    }
    precision_binding_ = {
      goal.mission_epoch, goal.action_token, requested_authority_epoch_,
      requested_authority_epoch_};
    if (!precision_controller_.bind_goal(goal, *precision_binding_, now)) {
      static_cast<void>(precision_binder_.release_active_goal(
          {goal.mission_epoch, goal.action_token}, now));
      precision_binding_.reset();
      return false;
    }
    RCLCPP_INFO(
      get_logger(), "%u号Pivot后开始D435i精靠；目标为插叉前100 mm安全位",
      current_step().station_id);
    return true;
  }

  void tick_precision_approach(const TaskCommand & command)
  {
    static_cast<void>(precision_binder_.tick(PrecisionBinder::Clock::now()));
    const auto decision = precision_controller_.tick(PrecisionController::Clock::now());
    if (decision.publish_intent) {
      intent_publisher_->publish(decision.intent);
    }
    if (decision.state != last_precision_state_) {
      last_precision_state_ = decision.state;
      RCLCPP_INFO(
        get_logger(), "D435i精靠: %s（%s）",
        tjy_forklift_docking::precision_motion_state_name(decision.state),
        decision.detail.c_str());
    }
    if (decision.completion_candidate) {
      RCLCPP_INFO(
        get_logger(), "%u号已到插叉前100 mm安全位，舵轮回中并保持PARK",
        current_step().station_id);
      if (!release_precision_goal()) {
        return;
      }
      static_cast<void>(complete_action(
          TaskAction::kPrecisionApproach, command.action_token));
      return;
    }
    if (decision.alignment_retry_required) {
      const auto geometry = precision_binder_.snapshot().message;
      RCLCPP_WARN(
        get_logger(),
        "%u号D435i精靠几何超界：纵向%.3f m，横向%.3f m，角度%.3f rad；"
        "自动退回同站托盘外对齐动作，不重跑Nav2/Pivot",
        current_step().station_id,
        geometry.longitudinal_error_m, geometry.lateral_error_m,
        geometry.heading_error_rad);
      if (!release_precision_goal()) {
        return;
      }
      static_cast<void>(return_to_alignment(
          TaskAction::kPrecisionApproach, command.action_token));
      return;
    }
    if (decision.state == tjy_forklift_docking::PrecisionMotionState::kManualReviewHold ||
      decision.state == tjy_forklift_docking::PrecisionMotionState::kPersistentFaultHold)
    {
      require_task_review(tjy_forklift_mission::RecoveryBoundary::kInternalFault);
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "D435i精靠已到不可自动重放边界：%s；持续PARK等待现场复核",
        decision.detail.c_str());
      return;
    }
  }

  bool request_new_authority(std::uint8_t authority)
  {
    // Owner从持久化文件恢复控制权epoch，通常远大于1。任务节点与Owner同进程
    // 并行启动时，必须先收到Owner发布的当前epoch，再申请下一epoch；否则把
    // 冷启动默认值0推算成epoch 1会被Owner判为重放并锁定整次运行。
    if (latest_owner_authority_epoch_ == 0U) {
      return false;
    }
    if (latest_owner_authority_epoch_ == std::numeric_limits<std::uint64_t>::max()) {
      epoch_exhausted_ = true;
      require_task_review(tjy_forklift_mission::RecoveryBoundary::kInternalFault);
      RCLCPP_ERROR(get_logger(), "Owner authority epoch已耗尽，持续PARK");
      return false;
    }
    desired_authority_ = authority;
    requested_authority_epoch_ = latest_owner_authority_epoch_ + 1U;
    authority_granted_ = false;
    return true;
  }

  std::optional<std::uint8_t> authority_for(TaskAction action) const noexcept
  {
    if (action == TaskAction::kFinalPark || action == TaskAction::kHold) {
      return HardwareFeedback::AUTHORITY_NONE;
    }
    if (action == TaskAction::kNavigate) {
      return HardwareFeedback::AUTHORITY_NAVIGATION;
    }
    if (action == TaskAction::kPrepareForkHeight || action == TaskAction::kPrepareTransportHeight ||
      action == TaskAction::kSetForkHeight)
    {
      return HardwareFeedback::AUTHORITY_FORK_HEIGHT;
    }
    if (action == TaskAction::kStationPivot ||
      action == TaskAction::kPickupOutsideApproach ||
      action == TaskAction::kFinalReversePivot ||
      action == TaskAction::kFinalReverse ||
      action == TaskAction::kFinalHeadingPivot ||
      action == TaskAction::kPrecisionApproach ||
      action == TaskAction::kDropoffIngress ||
      action == TaskAction::kInsertForks ||
      action == TaskAction::kWithdrawForks ||
      action == TaskAction::kRetreatClear)
    {
      return HardwareFeedback::AUTHORITY_DOCKING;
    }
    return std::nullopt;
  }

  bool ensure_action_authority(const TaskCommand & command)
  {
    const auto authority = authority_for(command.action);
    if (!authority.has_value()) {
      return true;
    }
    if (authority_action_token_ != command.action_token ||
      desired_authority_ != *authority)
    {
      if (!request_new_authority(*authority)) {
        return false;
      }
      authority_action_token_ = command.action_token;
      RCLCPP_INFO(
        get_logger(), "动作%s请求唯一Owner的%s控制权",
        tjy_forklift_bringup::simple_task_action_name(command.action),
        authority_name(*authority));
      return false;
    }
    if (!authority_granted_) {
      publish_desired_authority();
      return false;
    }
    return true;
  }

  bool complete_action(TaskAction action, std::uint64_t action_token)
  {
    if (!task_executor_.report_action_succeeded(action, action_token)) {
      require_task_review(tjy_forklift_mission::RecoveryBoundary::kInternalFault);
      RCLCPP_ERROR(get_logger(), "动作结果与唯一任务顺序不一致；持续PARK");
      return false;
    }
    if (!persist_mission_snapshot()) {
      return false;
    }
    authority_action_token_ = 0U;
    authority_granted_ = false;
    navigation_axis_arrived_ = false;
    const auto next = task_executor_.current_command();
    RCLCPP_INFO(
      get_logger(), "动作%s完成；下一动作%s，站点%u",
      tjy_forklift_bringup::simple_task_action_name(action),
      tjy_forklift_bringup::simple_task_action_name(next.action), next.station_id);
    return true;
  }

  bool return_to_alignment(TaskAction action, std::uint64_t action_token)
  {
    if (!task_executor_.report_realign_required(action, action_token)) {
      require_task_review(tjy_forklift_mission::RecoveryBoundary::kInternalFault);
      RCLCPP_ERROR(get_logger(), "接触前重新对齐结果与唯一任务顺序不一致；持续PARK");
      return false;
    }
    if (!persist_mission_snapshot()) {
      return false;
    }
    authority_action_token_ = 0U;
    authority_granted_ = false;
    navigation_axis_arrived_ = false;
    RCLCPP_WARN(
      get_logger(), "动作%s未进入接触区，自动回退到同一步骤的%s",
      tjy_forklift_bringup::simple_task_action_name(action),
      action == TaskAction::kPrecisionApproach ?
      "托盘外对齐动作" : "Nav2安全对齐点");
    return true;
  }

  void require_task_review(tjy_forklift_mission::RecoveryBoundary boundary)
  {
    static_cast<void>(task_executor_.require_manual_review(boundary));
    static_cast<void>(persist_mission_snapshot());
  }

  bool persist_mission_snapshot()
  {
    const auto snapshot = task_executor_.snapshot();
    if (snapshot.revision == last_saved_mission_revision_) {
      return true;
    }
    const auto result = snapshot_store_.save(snapshot);
    if (result.status != tjy_forklift_mission::SnapshotSaveStatus::kCommitted) {
      // 内存中的唯一任务状态立即转为Hold；即使磁盘本身故障，也不能依赖
      // 另一个布尔变量维持停车。下一次启动将由旧快照的物理边界继续拒绝盲目重放。
      static_cast<void>(task_executor_.require_manual_review(
          tjy_forklift_mission::RecoveryBoundary::kInternalFault));
      RCLCPP_ERROR(
        get_logger(), "任务物理边界无法可靠落盘，持续PARK：%s",
        result.detail.c_str());
      return false;
    }
    last_saved_mission_revision_ = snapshot.revision;
    return true;
  }

  bool release_precision_goal()
  {
    if (!precision_binding_.has_value()) {
      return false;
    }
    const auto binding = *precision_binding_;
    const auto now = PrecisionController::Clock::now();
    const bool controller_released = precision_controller_.release_goal(binding, now);
    const bool geometry_released = precision_binder_.release_active_goal(
      {binding.mission_epoch, binding.action_token}, PrecisionBinder::Clock::now());
    if (!controller_released || !geometry_released) {
      RCLCPP_ERROR(get_logger(), "D435i精靠动作身份无法完整释放，持续PARK");
      require_task_review(tjy_forklift_mission::RecoveryBoundary::kInternalFault);
      return false;
    }
    precision_binding_.reset();
    return true;
  }

  bool begin_fork_motion(const TaskCommand & command)
  {
    if (!task_executor_.current_plan().docking.has_value() ||
      (command.action != TaskAction::kInsertForks &&
      command.action != TaskAction::kWithdrawForks))
    {
      return false;
    }
    const bool inserting = command.action == TaskAction::kInsertForks;
    tjy_forklift_docking::DockingDecision decision;
    decision.phase = tjy_forklift_docking::DockingPhase::kInsertOrWithdraw;
    decision.action = inserting ?
      tjy_forklift_docking::DockingAction::kInsertForks :
      tjy_forklift_docking::DockingAction::kWithdrawForks;
    decision.mission_epoch = command.task_epoch;
    decision.revision = task_executor_.snapshot().revision;
    decision.action_token = command.action_token;
    const auto goal = tjy_forklift_docking::make_precision_goal(
      *task_executor_.current_plan().docking, decision, runtime_.vehicle, runtime_.mission);
    const auto now = PrecisionController::Clock::now();
    const tjy_forklift_docking::PrecisionDockAuthorityBinding binding{
      goal.mission_epoch, goal.action_token, requested_authority_epoch_,
      requested_authority_epoch_};
    if (!precision_binder_.bind_active_goal(
        decision, goal, PrecisionBinder::Clock::now()))
    {
      RCLCPP_ERROR(get_logger(), "直线插叉几何身份无法绑定，持续PARK");
      return false;
    }
    if (!precision_controller_.bind_goal(goal, binding, now)) {
      static_cast<void>(precision_binder_.release_active_goal(
          {goal.mission_epoch, goal.action_token}, PrecisionBinder::Clock::now()));
      RCLCPP_ERROR(get_logger(), "直线插叉控制身份无法绑定，已撤销几何身份并持续PARK");
      return false;
    }
    // Withdraw只会在同一简单执行器确认“取货插入完成、放货降叉完成”之后到达。
    // 该持久任务事实替代本车CAN协议中不存在的接触/插入传感器位。
    const bool withdraw_baseline_confirmed = !inserting &&
      task_executor_.decision().operation ==
      tjy_forklift_mission::MissionOperation::kDropoff &&
      task_executor_.decision().load_state ==
      tjy_forklift_mission::MissionLoadState::kLoaded;
    if (!insertion_evidence_.bind_goal(
        goal, requested_authority_epoch_, withdraw_baseline_confirmed,
        InsertionEvidence::Clock::now()))
    {
      // 三个原语必须表现为一次完整绑定。后半段失败时立即撤销已建立的
      // 几何和控制身份，避免下次人工处理看到一个无法解释的半绑定动作。
      static_cast<void>(precision_controller_.release_goal(binding, now));
      static_cast<void>(precision_binder_.release_active_goal(
          {goal.mission_epoch, goal.action_token}, PrecisionBinder::Clock::now()));
      RCLCPP_ERROR(get_logger(), "直线插叉证据身份无法绑定，已回滚前置身份并持续PARK");
      return false;
    }
    if (!inserting && reviewed_withdrawal_.has_value()) {
      const auto & review = *reviewed_withdrawal_;
      if (!insertion_evidence_.restore_withdrawal_checkpoint(
          review.completed_m, review.current_face))
      {
        // A failed checkpoint must never leave a live motion/geometry binding.
        // The evidence primitive retains its irreversible facts for review.
        static_cast<void>(precision_controller_.release_goal(binding, now));
        static_cast<void>(precision_binder_.release_active_goal(
            {goal.mission_epoch, goal.action_token}, PrecisionBinder::Clock::now()));
        RCLCPP_ERROR(get_logger(), "已复核抽叉行程不能绑定当前测量，保持PARK");
        return false;
      }
      reviewed_withdrawal_.reset();
    }
    precision_binding_ = binding;
    insertion_goal_ = goal;
    pending_owner_binding_sequence_ = 0U;
    owner_insertion_binding_active_ = false;
    last_fused_physical_revision_ = 0U;
    last_fork_motion_detail_.clear();
    RCLCPP_INFO(
      get_logger(), "%u号开始直线低速%s；完成只接受D435i、Owner轮速和控制里程计三源一致",
      current_step().station_id, inserting ? "插叉" : "抽叉");
    return true;
  }

  void update_insertion_physical_boundary(
    const tjy_forklift_docking::InsertionEvidenceSnapshot & evidence)
  {
    const auto before = task_executor_.snapshot().revision;
    if (evidence.state == tjy_forklift_docking::InsertionEvidenceState::kComplete) {
      const bool inserting = insertion_goal_.has_value() &&
        insertion_goal_->maneuver ==
        tjy_forklift_interfaces::action::PrecisionDock::Goal::MANEUVER_INSERT;
      static_cast<void>(task_executor_.observe_physical_state(
          inserting ?
          tjy_forklift_mission::PhysicalState{true, true, false, true, true} :
          tjy_forklift_mission::PhysicalState{false, false, false, true, false}));
    } else if (evidence.irreversible_region_entered) {
      static_cast<void>(task_executor_.observe_physical_state(
          {false, false, false, true, true}));
    }
    if (task_executor_.snapshot().revision != before) {
      static_cast<void>(persist_mission_snapshot());
    }
  }

  void observe_insertion_owner_state()
  {
    if (!insertion_goal_.has_value()) {
      return;
    }
    if (!owner_insertion_binding_active_ && pending_owner_binding_sequence_ != 0U) {
      tjy_forklift_hardware::OwnerDockingTransferBinding binding;
      binding.mission_epoch = insertion_goal_->mission_epoch;
      binding.action_token = insertion_goal_->action_token;
      binding.owner_authority_epoch = requested_authority_epoch_;
      binding.authority_token = requested_authority_epoch_;
      binding.operation =
        insertion_goal_->maneuver ==
        tjy_forklift_interfaces::action::PrecisionDock::Goal::MANEUVER_INSERT ?
        tjy_forklift_hardware::OwnerDockingTransferOperation::kInsert :
        tjy_forklift_hardware::OwnerDockingTransferOperation::kWithdraw;
      binding.initial_intent_sequence = pending_owner_binding_sequence_;
      owner_insertion_binding_active_ = owner_->bind_docking_transfer_action(binding);
    }
    if (!owner_insertion_binding_active_) {
      return;
    }
    const auto direct = owner_->latest_direct_observation();
    if (!direct.has_value() || !direct->docking_transfer_status.has_value()) {
      return;
    }
    const auto & physical = *direct->docking_transfer_status;
    // 同revision也可能发生健康状态变化；融合器统一去重，禁止在接线层吞掉失效通知。
    static_cast<void>(insertion_evidence_.observe_owner_physical(
        physical, InsertionEvidence::Clock::now()));
  }

  void finish_fork_motion(
    const TaskCommand & command,
    const tjy_forklift_docking::InsertionEvidenceSnapshot & evidence)
  {
    if (!insertion_goal_.has_value() || !precision_binding_.has_value()) {
      require_task_review(task_executor_.decision().recovery_boundary);
      return;
    }
    update_insertion_physical_boundary(evidence);
    const auto verified_path = command.action == TaskAction::kInsertForks ?
      insertion_evidence_.completed_insertion_path(InsertionEvidence::Clock::now()) :
      std::nullopt;
    if (command.action == TaskAction::kInsertForks && !verified_path.has_value()) {
      require_task_review(task_executor_.decision().recovery_boundary);
      RCLCPP_ERROR(get_logger(), "完整插叉缺少新鲜停稳的已验证路径，保持PARK");
      return;
    }
    const auto identity = tjy_forklift_hardware::OwnerDockingActionIdentity{
      insertion_goal_->mission_epoch, insertion_goal_->action_token};
    const bool owner_released = !owner_insertion_binding_active_ ||
      owner_->release_docking_transfer_action(identity);
    const bool evidence_released = insertion_evidence_.release_goal(
      identity.mission_epoch, identity.action_token, InsertionEvidence::Clock::now());
    const bool precision_released = release_precision_goal();
    if (!owner_released || !evidence_released || !precision_released) {
      require_task_review(task_executor_.decision().recovery_boundary);
      RCLCPP_ERROR(get_logger(), "插叉完成身份释放不完整，持续PARK且不进入升叉");
      return;
    }
    owner_insertion_binding_active_ = false;
    if (verified_path.has_value()) {
      completed_pickup_path_ = verified_path;
      const auto face = insertion_evidence_.carried_target_face();
      if (!face.has_value() || !task_executor_.record_carried_pallet_geometry(
          {identity.action_token, face->x, face->y, face->theta}))
      {
        require_task_review(task_executor_.decision().recovery_boundary);
        RCLCPP_ERROR(get_logger(), "完整插入的托盘几何不能随动作检查点保存；持续PARK");
        return;
      }
    }
    insertion_goal_.reset();
    RCLCPP_INFO(
      get_logger(), "%u号三源一致确认%s%.3f m；已持久化物理边界并保持PARK",
      current_step().station_id,
      command.action == TaskAction::kInsertForks ? "插入" : "抽出",
      evidence.odometry_progress_m);
    static_cast<void>(complete_action(command.action, command.action_token));
  }

  void tick_fork_motion(const TaskCommand & command)
  {
    observe_insertion_owner_state();
    static_cast<void>(precision_binder_.tick(PrecisionBinder::Clock::now()));
    const auto evidence = insertion_evidence_.tick(InsertionEvidence::Clock::now());
    update_insertion_physical_boundary(evidence);
    publish_pallet_target();
    if (task_executor_.current_command().action == TaskAction::kHold) {
      const auto hold_time = PrecisionController::Clock::now();
      static_cast<void>(precision_controller_.deactivate(hold_time));
      const auto hold = precision_controller_.tick(hold_time);
      if (hold.publish_intent) {
        intent_publisher_->publish(hold.intent);
      }
      return;
    }
    if (evidence.transfer_status.has_value() &&
      evidence.transfer_status->feedback_revision > last_fused_physical_revision_)
    {
      last_fused_physical_revision_ = evidence.transfer_status->feedback_revision;
      static_cast<void>(precision_controller_.observe_physical(
          *evidence.transfer_status, PrecisionController::Clock::now()));
    }
    const bool evidence_ready =
      evidence.state == tjy_forklift_docking::InsertionEvidenceState::kTracking ||
      evidence.state == tjy_forklift_docking::InsertionEvidenceState::kComplete;
    const auto decision = precision_controller_.tick(
      PrecisionController::Clock::now(), evidence_ready,
      insertion_evidence_.remaining_travel_m(InsertionEvidence::Clock::now()));
    const auto detail = evidence.detail + "；" + decision.detail +
      (owner_insertion_binding_active_ ? "；Owner已绑定" : "；等待Owner绑定");
    if (detail != last_fork_motion_detail_) {
      last_fork_motion_detail_ = detail;
      RCLCPP_INFO(
        get_logger(), "插退叉状态：%s；位移[m] 相机=%.4f 轮速积分=%.4f 定位=%.4f",
        detail.c_str(), evidence.vision_progress_m, evidence.traction_progress_m,
        evidence.odometry_progress_m);
    }
    if (decision.publish_intent) {
      intent_publisher_->publish(decision.intent);
      if (!owner_insertion_binding_active_) {
        pending_owner_binding_sequence_ = decision.intent.sequence;
      }
    }
    if (evidence.state == tjy_forklift_docking::InsertionEvidenceState::kComplete &&
      decision.completion_candidate)
    {
      finish_fork_motion(command, evidence);
      return;
    }
    if (evidence.state == tjy_forklift_docking::InsertionEvidenceState::kManualReviewHold ||
      evidence.state == tjy_forklift_docking::InsertionEvidenceState::kFault ||
      decision.state == tjy_forklift_docking::PrecisionMotionState::kManualReviewHold ||
      decision.state == tjy_forklift_docking::PrecisionMotionState::kPersistentFaultHold)
    {
      require_task_review(task_executor_.decision().recovery_boundary);
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "插叉证据或直线控制进入保持：%s；进程继续PARK且禁止盲目重放",
        evidence.detail.c_str());
    }
  }

  bool begin_fork_height(const TaskCommand & command)
  {
    if (!task_executor_.current_plan().docking.has_value() ||
      (command.action != TaskAction::kPrepareForkHeight &&
      command.action != TaskAction::kPrepareTransportHeight &&
      command.action != TaskAction::kSetForkHeight))
    {
      return false;
    }
    tjy_forklift_docking::DockingDecision decision;
    decision.phase = tjy_forklift_docking::DockingPhase::kLiftOrLower;
    decision.action = tjy_forklift_docking::DockingAction::kSetTransferHeight;
    decision.mission_epoch = command.task_epoch;
    decision.revision = task_executor_.snapshot().revision;
    decision.action_token = command.action_token;
    auto goal = tjy_forklift_docking::make_fork_height_goal(
      *task_executor_.current_plan().docking, decision, runtime_.vehicle, runtime_.mission);
    if (command.action == TaskAction::kPrepareForkHeight) {
      // 旧完整循环在两次插叉前都先把空叉降至取货高度。直接复用同一升降
      // 原语，只替换为vehicle.yaml中的另一个核准目标，不建立第二套控制器。
      goal.target_height_m = runtime_.vehicle.fork.pickup_and_dropoff_height_m;
      goal.tolerance_m = runtime_.vehicle.fork.pickup_dropoff_tolerance_m;
    } else if (command.action == TaskAction::kPrepareTransportHeight) {
      goal.target_height_m = runtime_.vehicle.fork.transport_height_m;
      goal.tolerance_m = runtime_.vehicle.fork.transport_tolerance_m;
    }
    const auto now = ForkHeightRuntime::Clock::now();
    if (!fork_height_runtime_.accept_goal(goal, now)) {
      RCLCPP_ERROR(get_logger(), "货叉高度目标无法由现有升降原语接收");
      return false;
    }
    const tjy_forklift_hardware::SetForkHeightOwnerAuthorityBinding binding{
      {goal.mission_epoch, goal.action_token}, requested_authority_epoch_,
      requested_authority_epoch_};
    if (!fork_height_runtime_.bind_owner_authority(binding, now)) {
      static_cast<void>(fork_height_runtime_.cancel_goal(
          binding.parent, ForkHeightRuntime::Clock::now()));
      RCLCPP_ERROR(get_logger(), "运输高度动作无法绑定唯一Owner，已保持PARK");
      return false;
    }
    lift_goal_ = goal;
    lift_boundary_persisted_ = false;
    RCLCPP_INFO(
      get_logger(), "%u号开始%s；目标%.3f m、容差%.3f m，均来自vehicle.yaml",
      current_step().station_id,
      command.action == TaskAction::kPrepareForkHeight ? "插叉前高度准备" : "装卸升降",
      goal.target_height_m, goal.tolerance_m);
    return true;
  }

  void mark_lift_boundary()
  {
    if (lift_boundary_persisted_) {
      return;
    }
    const auto before = task_executor_.snapshot().revision;
    static_cast<void>(task_executor_.observe_physical_state(
        {true, true, true, true, true}));
    if (task_executor_.snapshot().revision != before && !persist_mission_snapshot()) {
      return;
    }
    lift_boundary_persisted_ = true;
  }

  void tick_fork_height(const TaskCommand & command)
  {
    const auto snapshot = fork_height_runtime_.tick(ForkHeightRuntime::Clock::now());
    if (snapshot.state != last_lift_state_) {
      last_lift_state_ = snapshot.state;
      RCLCPP_INFO(
        get_logger(), "货叉升降: %s（%s）",
        tjy_forklift_hardware::set_fork_height_server_state_name(snapshot.state),
        snapshot.detail.c_str());
    }
    // AwaitingOwnerCycle表示首个非PARK升降心跳已交给唯一Owner。先持久化
    // “升降中”边界，进程异常重启后不得盲目重放升叉。
    if (command.action != TaskAction::kPrepareForkHeight &&
      (snapshot.state == ForkHeightState::kAwaitingOwnerCycle ||
      snapshot.state == ForkHeightState::kExecuting))
    {
      mark_lift_boundary();
    }
    if (snapshot.state == ForkHeightState::kSucceeded && snapshot.result.has_value() &&
      snapshot.result->success && lift_goal_.has_value())
    {
      const tjy_forklift_hardware::OwnerDockingActionIdentity identity{
        lift_goal_->mission_epoch, lift_goal_->action_token};
      if (!fork_height_runtime_.release_goal(identity, ForkHeightRuntime::Clock::now())) {
        require_task_review(tjy_forklift_mission::RecoveryBoundary::kLiftInProgress);
        RCLCPP_ERROR(get_logger(), "升叉完成但唯一Owner身份释放失败；持续PARK");
        return;
      }
      lift_goal_.reset();
      RCLCPP_INFO(
        get_logger(), "%u号货叉已稳定到目标高度%.3f m",
        current_step().station_id, snapshot.result->final_height_m);
      static_cast<void>(complete_action(command.action, command.action_token));
      return;
    }
    if (snapshot.state == ForkHeightState::kCancelledHold ||
      snapshot.state == ForkHeightState::kFaultHold)
    {
      require_task_review(tjy_forklift_mission::RecoveryBoundary::kLiftInProgress);
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "升降原语进入不可自动重放保持：%s；进程继续PARK",
        snapshot.detail.c_str());
    }
  }

  bool begin_retreat(
    const TaskCommand & command,
    const std::optional<geometry_msgs::msg::TransformStamped> & odometry_to_map)
  {
    if (!task_executor_.current_plan().docking.has_value() ||
      command.action != TaskAction::kRetreatClear)
    {
      return false;
    }
    tjy_forklift_docking::DockingDecision decision;
    decision.phase = tjy_forklift_docking::DockingPhase::kRetreatClear;
    decision.action = tjy_forklift_docking::DockingAction::kRetreatClear;
    decision.mission_epoch = command.task_epoch;
    decision.revision = task_executor_.snapshot().revision;
    decision.action_token = command.action_token;
    const auto goal = tjy_forklift_docking::make_retreat_clear_goal(
      *task_executor_.current_plan().docking, decision,
      runtime_.vehicle, runtime_.mission);
    std::optional<tjy_forklift_docking::ObservedRetreatSegment> observed;
    if (task_executor_.decision().operation == tjy_forklift_mission::MissionOperation::kPickup) {
      // This executor's insert -> lift -> retreat order advances two tokens.
      // A previous pickup's path cannot be reused for a later pickup or restart.
      if (completed_pickup_path_.has_value() && command.action_token >= 2U &&
        completed_pickup_path_->mission_epoch == command.task_epoch &&
        completed_pickup_path_->action_token == command.action_token - 2U)
      {
        if (!odometry_to_map.has_value()) {return false;}
        observed = tjy_forklift_docking::make_observed_retreat_segment(
          *completed_pickup_path_, *odometry_to_map, runtime_.mission.frame_id);
      } else if (reviewed_pickup_retreat_.has_value() &&
        command.action_token == reviewed_pickup_retreat_->path.insertion.action_token + 2U)
      {
        // The single Mission executor has checked the exact old snapshot and
        // consumed this attended review by advancing its durable epoch/revision.
        observed = reviewed_pickup_retreat_->path;
        observed->insertion.mission_epoch = command.task_epoch;
      }
      if (!observed.has_value()) {return false;}
    }
    if (!retreat_executor_.start(
        *task_executor_.current_plan().docking, goal,
        requested_authority_epoch_, RetreatExecutor::Clock::now(), observed, odometry_to_map))
    {
      return false;
    }
    retreat_goal_ = goal;
    const auto & target = observed.has_value() ? observed->entry_pose :
      task_executor_.current_plan().docking->retreat_clear_pose;
    RCLCPP_INFO(
      get_logger(), "%u号开始直线退离至核验目标(%.3f, %.3f)",
      current_step().station_id,
      target.x_m, target.y_m);
    return true;
  }

  bool begin_dropoff_ingress(const TaskCommand & command)
  {
    if (!task_executor_.current_plan().docking.has_value() ||
      command.action != TaskAction::kDropoffIngress)
    {
      return false;
    }
    const auto identity = tjy_forklift_docking::DockingActionIdentity{
      command.task_epoch, command.action_token};
    if (!retreat_executor_.start_dropoff_ingress(
        *task_executor_.current_plan().docking, identity,
        requested_authority_epoch_, RetreatExecutor::Clock::now()))
    {
      return false;
    }
    tjy_forklift_interfaces::action::RetreatClear::Goal active;
    active.mission_epoch = identity.mission_epoch;
    active.action_token = identity.action_token;
    active.station_id = "station_" + std::to_string(command.station_id);
    retreat_goal_ = std::move(active);
    const auto & target = task_executor_.current_plan().docking->nominal_dock_pose;
    RCLCPP_INFO(
      get_logger(), "%u号沿YAML中心线反向进入放货位(%.3f, %.3f)，不使用D435i",
      command.station_id, target.x_m, target.y_m);
    return true;
  }

  bool begin_pickup_outside_approach(const TaskCommand & command)
  {
    if (!task_executor_.current_plan().docking.has_value() ||
      command.action != TaskAction::kPickupOutsideApproach)
    {
      return false;
    }
    const auto identity = tjy_forklift_docking::DockingActionIdentity{
      command.task_epoch, command.action_token};
    if (!retreat_executor_.start_pickup_outside_approach(
        *task_executor_.current_plan().docking, identity,
        requested_authority_epoch_, RetreatExecutor::Clock::now()))
    {
      return false;
    }
    tjy_forklift_interfaces::action::RetreatClear::Goal active;
    active.mission_epoch = identity.mission_epoch;
    active.action_token = identity.action_token;
    active.station_id = "station_1";
    retreat_goal_ = std::move(active);
    const auto & target = task_executor_.current_plan().docking->reviewed_alignment_pose;
    RCLCPP_INFO(
      get_logger(),
      "1号Pivot后沿map核准通道低速进入pre-dock(%.3f, %.3f)，到达后再启用D435i",
      target.x_m, target.y_m);
    return true;
  }

  bool begin_final_reverse(const TaskCommand & command)
  {
    if (command.action != TaskAction::kFinalReverse ||
      !task_executor_.current_plan().final_parking.has_value())
    {
      return false;
    }
    const auto measured = latest_map_pose();
    const auto parking = measured.has_value() ?
      tjy_forklift_bringup::make_live_final_parking_plan(runtime_.mission, *measured) :
      std::nullopt;
    if (!parking.has_value()) {return false;}
    const auto identity = tjy_forklift_docking::DockingActionIdentity{
      command.task_epoch, command.action_token};
    if (!retreat_executor_.start_reverse_positioning(
        parking->reverse_start_pose, parking->reverse_target_pose, identity,
        requested_authority_epoch_, RetreatExecutor::Clock::now()))
    {
      return false;
    }
    tjy_forklift_interfaces::action::RetreatClear::Goal active;
    active.mission_epoch = identity.mission_epoch;
    active.action_token = identity.action_token;
    active.station_id = "station_4";
    retreat_goal_ = std::move(active);
    RCLCPP_INFO(
      get_logger(), "4号沿旧实车核准直线倒入最终点(%.3f, %.3f)",
      parking->reverse_target_pose.x_m, parking->reverse_target_pose.y_m);
    return true;
  }

  void tick_straight_motion(const TaskCommand & command)
  {
    const auto snapshot = retreat_executor_.tick(RetreatExecutor::Clock::now());
    if (snapshot.publish_intent) {
      intent_publisher_->publish(snapshot.intent);
    }
    if (snapshot.state != last_retreat_state_) {
      last_retreat_state_ = snapshot.state;
      RCLCPP_INFO(
        get_logger(), "定位约束直线动作: %s（%s，剩余%.3f m，横偏%+.3f m，航向差%+.4f rad，沿向进度%+.3f m）",
        tjy_forklift_docking::constrained_retreat_state_name(snapshot.state),
        snapshot.detail.c_str(), snapshot.distance_remaining_m,
        snapshot.lateral_error_m, snapshot.heading_error_rad, snapshot.progress_m);
    }
    if (snapshot.state == RetreatState::kSucceeded && retreat_goal_.has_value()) {
      const tjy_forklift_docking::DockingActionIdentity identity{
        retreat_goal_->mission_epoch, retreat_goal_->action_token};
      if (!retreat_executor_.release_goal(identity, RetreatExecutor::Clock::now())) {
        require_task_review(task_executor_.decision().recovery_boundary);
        RCLCPP_ERROR(get_logger(), "直线动作完成身份无法释放；持续PARK");
        return;
      }
      retreat_goal_.reset();
      const char * label = command.action == TaskAction::kPickupOutsideApproach ?
        "取货托盘外进场" :
        (command.action == TaskAction::kDropoffIngress ? "放货直线进场" :
        (command.action == TaskAction::kFinalReverse ? "4号末端倒车" : "装卸退离"));
      RCLCPP_INFO(
        get_logger(), "%u号%s完成",
        current_step().station_id, label);
      static_cast<void>(complete_action(command.action, command.action_token));
      return;
    }
    if (snapshot.state == RetreatState::kAlignmentRequired &&
      command.action == TaskAction::kDropoffIngress && retreat_goal_.has_value() &&
      task_executor_.decision().recovery_boundary ==
      tjy_forklift_mission::RecoveryBoundary::kReversible)
    {
      const tjy_forklift_docking::DockingActionIdentity identity{
        retreat_goal_->mission_epoch, retreat_goal_->action_token};
      if (retreat_executor_.release_goal(identity, RetreatExecutor::Clock::now())) {
        retreat_goal_.reset();
        static_cast<void>(return_to_alignment(command.action, command.action_token));
        return;
      }
      return;
    }
    if (snapshot.state == RetreatState::kManualReviewHold ||
      snapshot.state == RetreatState::kPersistentFaultHold)
    {
      require_task_review(task_executor_.decision().recovery_boundary);
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "定位约束直线原语进入不可自动重放保持：%s；进程继续PARK",
        snapshot.detail.c_str());
    }
  }

  Navigate::Goal alignment_goal() const
  {
    const auto & pose = task_executor_.current_plan().navigation_pose;
    Navigate::Goal goal;
    goal.pose.header.stamp = now();
    goal.pose.header.frame_id = runtime_.mission.frame_id;
    goal.pose.pose.position.x = pose.x_m;
    goal.pose.pose.position.y = pose.y_m;
    goal.pose.pose.orientation.z = std::sin(pose.yaw_rad / 2.0);
    goal.pose.pose.orientation.w = std::cos(pose.yaw_rad / 2.0);
    // 这里只要求Nav2把车送入托盘外的Pivot轴心区域；最终航向由现有
    // StationPivot闭环完成，不能让普通Nav2在近目标处请求叉车原地旋转。
    if (task_executor_.current_plan().final_parking.has_value()) {
      goal.behavior_tree = runtime_.mission.navigation.runtime.parking_handoff_behavior_tree_path;
    } else if (task_executor_.current_plan().requires_pivot()) {
      goal.behavior_tree =
        runtime_.mission.navigation.runtime.docking_alignment_behavior_tree_path;
    }
    return goal;
  }

  void send_goal(const TaskCommand & command)
  {
    if (navigation_retry_action_token_ != command.action_token) {
      navigation_retry_action_token_ = command.action_token;
      navigation_retry_count_ = 0U;
      navigation_retry_not_before_.reset();
    }
    rclcpp_action::Client<Navigate>::SendGoalOptions options;
    options.goal_response_callback = [this, command](const GoalHandle::SharedPtr & handle) {
        if (!handle) {
          goal_active_ = false;
          require_task_review(tjy_forklift_mission::RecoveryBoundary::kInternalFault);
          RCLCPP_ERROR(
            get_logger(), "Nav2拒绝%u号导航点，保持PARK且不盲目重发",
            current_step().station_id);
        } else {
          RCLCPP_INFO(get_logger(), "Nav2已接收%u号导航点", current_step().station_id);
        }
      };
    options.result_callback = [this, command](const GoalHandle::WrappedResult & result) {
        goal_active_ = false;
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          navigation_retry_count_ = 0U;
          navigation_retry_not_before_.reset();
          RCLCPP_INFO(
            get_logger(),
            "%u号导航点完成", command.station_id);
          static_cast<void>(complete_action(TaskAction::kNavigate, command.action_token));
          return;
        }
        if (result.code == rclcpp_action::ResultCode::ABORTED &&
          navigation_retry_count_ <
          runtime_.mission.failure_policy.max_navigation_retries_per_step)
        {
          ++navigation_retry_count_;
          navigation_retry_not_before_ = std::chrono::steady_clock::now() +
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(
              runtime_.mission.navigation.nav2.wait_retry_duration_s));
          // 旧完整循环发生过一次Nav2生命周期掉线，官方Lifecycle Manager恢复后
          // 同一目标第二次成功。这里只复现一次有界重发，等待期间Owner持续PARK。
          RCLCPP_WARN(
            get_logger(),
            "%u号Nav2中止；等待重新ACTIVE后重发同一目标（仅此一次）",
            command.station_id);
          return;
        }
        // CANCELED可能来自操作员或外部取消，不能自动恢复；同一步骤第二次
        // ABORTED同样保持PARK，避免把持续故障伪装成无限重试。
        require_task_review(tjy_forklift_mission::RecoveryBoundary::kInternalFault);
        RCLCPP_ERROR(
          get_logger(), "%u号导航Action异常终止（code=%d），保持PARK等待复核",
          current_step().station_id, static_cast<int>(result.code));
      };
    goal_active_ = true;
    navigation_client_->async_send_goal(alignment_goal(), options);
  }

  void query_navigation_active(const TaskCommand & command)
  {
    navigation_state_query_pending_ = true;
    navigation_state_client_->async_send_request(
      std::make_shared<lifecycle_msgs::srv::GetState::Request>(),
      [this, command](rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedFuture future) {
        navigation_state_query_pending_ = false;
        const auto current = task_executor_.current_command();
        if (!authority_granted_ || goal_active_ || current.action == TaskAction::kHold ||
          current.action != TaskAction::kNavigate ||
          current.action_token != command.action_token)
        {
          return;
        }
        try {
          const auto state = future.get();
          if (!state ||
            state->current_state.id !=
            lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
          {
            return;
          }
        } catch (const std::exception & error) {
          RCLCPP_WARN(
            get_logger(), "读取Nav2激活状态失败，继续PARK等待：%s", error.what());
          return;
        }
        // Action服务在bt_navigator完成配置时已经出现，但只有ACTIVE后才接受目标。
        // 等到官方生命周期状态确认后只发送一次，避免启动阶段拒绝或外层盲目重试。
        send_goal(command);
      });
  }

  void publish_pallet_target(bool allow_tracking = true)
  {
    const auto command = task_executor_.current_command();
    tjy_forklift_interfaces::msg::PalletTargetEvidence message;
    if (allow_tracking &&
      (command.action == TaskAction::kInsertForks || command.action == TaskAction::kWithdrawForks)) {
      const auto target = insertion_evidence_.pallet_target(InsertionEvidence::Clock::now());
      if (target.has_value() && target->mission_epoch == command.task_epoch &&
        target->action_token == command.action_token) {message = *target;}
    }
    message.header.frame_id = runtime_.vehicle.base_frame;
    message.mission_epoch = command.task_epoch;
    message.mission_revision = task_executor_.snapshot().revision;
    message.action_token = command.action_token;
    target_publisher_->publish(message);
  }

  void tick()
  {
    publish_runtime_facts();
    const auto command = task_executor_.current_command();
    if (command.action != TaskAction::kInsertForks && command.action != TaskAction::kWithdrawForks) {
      publish_pallet_target(false);
    }
    if (command.action == TaskAction::kHold || command.action == TaskAction::kFinalPark)
    {
      // 完成4号任务或进入保持态后明确把唯一Owner切回NONE。Owner随后原生
      // 按60 ms持续发送PARK，不依赖上一条运动意图自然过期来停车。
      static_cast<void>(ensure_action_authority(command));
      return;
    }
    if (!ensure_action_authority(command)) {
      publish_pallet_target(false);
      return;
    }
    if ((((command.action == TaskAction::kFinalReversePivot ||
      command.action == TaskAction::kFinalHeadingPivot) && !pivot_goal_.has_value()) ||
      (command.action == TaskAction::kFinalReverse && !retreat_goal_.has_value())) &&
      !latest_map_pose().has_value())
    {
      return;
    }

    switch (command.action) {
      case TaskAction::kNavigate:
        if (task_executor_.current_plan().requires_pivot() &&
          navigation_axis_arrived_ && !goal_active_)
        {
          RCLCPP_INFO(
            get_logger(), "车辆已到达%u号导航轴心%.0f mm范围；跳过重复Nav2平移",
            command.station_id,
            runtime_.mission.acceptance.pickup_arrival_axis_tolerance_m * 1000.0);
          static_cast<void>(complete_action(TaskAction::kNavigate, command.action_token));
          return;
        }
        if (goal_active_ || !navigation_client_->action_server_is_ready() ||
          navigation_state_query_pending_ ||
          !navigation_state_client_->service_is_ready())
        {
          return;
        }
        if (navigation_retry_not_before_.has_value()) {
          if (std::chrono::steady_clock::now() < *navigation_retry_not_before_) {
            return;
          }
          navigation_retry_not_before_.reset();
        }
        query_navigation_active(command);
        return;
      case TaskAction::kStationPivot:
      case TaskAction::kFinalReversePivot:
      case TaskAction::kFinalHeadingPivot:
        if (!pivot_goal_.has_value() && !begin_pivot(command)) {
          require_task_review(tjy_forklift_mission::RecoveryBoundary::kInternalFault);
          RCLCPP_ERROR(get_logger(), "Pivot任务无法建立；持续PARK");
          return;
        }
        tick_pivot(command);
        return;
      case TaskAction::kFinalReverse:
        if (!retreat_goal_.has_value() && !begin_final_reverse(command)) {
          require_task_review(task_executor_.decision().recovery_boundary);
          RCLCPP_ERROR(get_logger(), "4号定位约束倒车无法建立；持续PARK");
          return;
        }
        tick_straight_motion(command);
        return;
      case TaskAction::kPickupOutsideApproach:
        if (!retreat_goal_.has_value() && !begin_pickup_outside_approach(command)) {
          require_task_review(task_executor_.decision().recovery_boundary);
          RCLCPP_ERROR(get_logger(), "1号取货托盘外进场无法建立；持续PARK");
          return;
        }
        tick_straight_motion(command);
        return;
      case TaskAction::kPrecisionApproach:
        if (!precision_binding_.has_value() && !begin_precision_approach(command)) {
          require_task_review(tjy_forklift_mission::RecoveryBoundary::kInternalFault);
          RCLCPP_ERROR(get_logger(), "D435i精靠任务无法建立；持续PARK");
          return;
        }
        tick_precision_approach(command);
        return;
      case TaskAction::kDropoffIngress:
        if (!retreat_goal_.has_value() && !begin_dropoff_ingress(command)) {
          require_task_review(task_executor_.decision().recovery_boundary);
          RCLCPP_ERROR(get_logger(), "放货定位直线进场无法建立；持续PARK");
          return;
        }
        tick_straight_motion(command);
        return;
      case TaskAction::kInsertForks:
      case TaskAction::kWithdrawForks:
        if (!insertion_goal_.has_value() && !begin_fork_motion(command)) {
          require_task_review(task_executor_.decision().recovery_boundary);
          RCLCPP_ERROR(get_logger(), "直线插退叉任务无法建立；持续PARK");
          return;
        }
        tick_fork_motion(command);
        return;
      case TaskAction::kPrepareForkHeight:
      case TaskAction::kPrepareTransportHeight:
      case TaskAction::kSetForkHeight:
        if (!lift_goal_.has_value() && !begin_fork_height(command)) {
          require_task_review(task_executor_.decision().recovery_boundary);
          RCLCPP_ERROR(get_logger(), "货叉高度任务无法建立；持续PARK");
          return;
        }
        tick_fork_height(command);
        return;
      case TaskAction::kRetreatClear: {
        std::optional<geometry_msgs::msg::TransformStamped> odometry_to_map;
        if (!retreat_goal_.has_value() &&
          task_executor_.decision().operation == tjy_forklift_mission::MissionOperation::kPickup)
        {
          try {
            odometry_to_map = tf_buffer_.lookupTransform(
              runtime_.mission.frame_id, runtime_.mission.localization.odom_frame,
              tf2::TimePointZero);
            const double age = (now() - rclcpp::Time(odometry_to_map->header.stamp)).seconds();
            if (age < 0.0 || age >= runtime_.mission.localization.tracked_pose_timeout_s) {
              return;
            }
          } catch (const tf2::TransformException &) {
            // No return line may be admitted until its current frame transform
            // exists. Owner keeps PARK while this input is unavailable.
            return;
          }
        }
        if (!retreat_goal_.has_value() && !begin_retreat(command, odometry_to_map)) {
          require_task_review(task_executor_.decision().recovery_boundary);
          RCLCPP_ERROR(get_logger(), "直线退离任务无法建立；持续PARK");
          return;
        }
        tick_straight_motion(command);
        return;
      }
      case TaskAction::kFinalPark:
      case TaskAction::kHold:
      default:
        return;
    }
  }

  const tjy_forklift_config::RuntimeConfiguration runtime_;
  const tjy_forklift_sensors::SensorConfiguration sensors_;
  const std::shared_ptr<tjy_forklift_hardware::CanOwnerLifecycleNode> owner_;
  std::optional<tjy_forklift_docking::VerifiedInsertionPath> completed_pickup_path_;
  const std::optional<tjy_forklift_bringup::ReviewedPickupRetreat> reviewed_pickup_retreat_;
  std::optional<tjy_forklift_bringup::ReviewedWithdrawal> reviewed_withdrawal_;
  tjy_forklift_bringup::SimpleTaskExecutor task_executor_;
  tjy_forklift_mission::MissionSnapshotStore snapshot_store_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<tjy_forklift_interfaces::msg::ControlAuthority>::SharedPtr
    authority_publisher_;
  rclcpp::Publisher<tjy_forklift_interfaces::msg::MissionLoadState>::SharedPtr
    load_publisher_;
  rclcpp::Publisher<tjy_forklift_interfaces::msg::PalletTargetEvidence>::SharedPtr target_publisher_;
  rclcpp::Publisher<tjy_forklift_interfaces::msg::MissionKeepoutState>::SharedPtr
    keepout_publisher_;
  rclcpp::Publisher<tjy_forklift_interfaces::msg::VehicleIntent>::SharedPtr
    intent_publisher_;
  rclcpp::Subscription<HardwareFeedback>::SharedPtr feedback_subscription_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::SafetyGate>::SharedPtr
    safety_subscription_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::LocalizationQuality>::SharedPtr
    localization_subscription_;
  rclcpp::Subscription<
    tjy_forklift_interfaces::msg::PrecisionGeometryObservation>::SharedPtr
    precision_observation_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
    control_odometry_subscription_;
  rclcpp_action::Client<Navigate>::SharedPtr navigation_client_;
  rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr
    navigation_state_client_;
  rclcpp::TimerBase::SharedPtr timer_;
  PivotController pivot_controller_;
  PrecisionBinder precision_binder_;
  PrecisionController precision_controller_;
  InsertionEvidence insertion_evidence_;
  RetreatExecutor retreat_executor_;
  std::shared_ptr<tjy_forklift_hardware::CanOwnerSetForkHeightBackend>
    fork_height_backend_;
  ForkHeightRuntime fork_height_runtime_;
  std::optional<tjy_forklift_docking::PrecisionDockAuthorityBinding>
    precision_binding_;
  std::optional<tjy_forklift_docking::StationPivotGoal> pivot_goal_;
  std::optional<tjy_forklift_interfaces::action::PrecisionDock::Goal>
    insertion_goal_;
  std::optional<tjy_forklift_interfaces::action::SetForkHeight::Goal>
    lift_goal_;
  std::optional<tjy_forklift_interfaces::action::RetreatClear::Goal>
    retreat_goal_;
  std::uint64_t requested_authority_epoch_{};
  std::uint64_t latest_owner_authority_epoch_{};
  std::uint64_t authority_action_token_{};
  std::uint8_t desired_authority_{HardwareFeedback::AUTHORITY_NAVIGATION};
  bool authority_granted_{};
  bool epoch_exhausted_{};
  bool goal_active_{};
  bool navigation_state_query_pending_{};
  std::uint32_t navigation_retry_count_{};
  std::uint32_t final_reverse_alignment_corrections_{};
  std::uint64_t navigation_retry_action_token_{};
  std::optional<std::chrono::steady_clock::time_point> navigation_retry_not_before_;
  bool navigation_axis_arrived_{};
  bool owner_insertion_binding_active_{};
  std::string last_fork_motion_detail_;
  bool lift_boundary_persisted_{};
  std::uint64_t pending_owner_binding_sequence_{};
  std::uint64_t last_fused_physical_revision_{};
  std::uint64_t last_saved_mission_revision_{};
  tjy_forklift_docking::StationPivotState last_pivot_state_{
    tjy_forklift_docking::StationPivotState::kInactivePark};
  tjy_forklift_docking::PrecisionMotionState last_precision_state_{
    tjy_forklift_docking::PrecisionMotionState::kInactive};
  ForkHeightState last_lift_state_{ForkHeightState::kInactive};
  RetreatState last_retreat_state_{RetreatState::kInactive};
};

}  // namespace

namespace tjy_forklift_bringup
{

std::shared_ptr<rclcpp::Node> make_simple_task_node(
  tjy_forklift_config::RuntimeConfiguration runtime,
  tjy_forklift_sensors::SensorConfiguration sensors,
  tjy_forklift_mission::MissionSnapshot task_snapshot,
  std::shared_ptr<tjy_forklift_hardware::CanOwnerLifecycleNode> owner,
  std::optional<ReviewedPickupRetreat> reviewed,
  std::optional<ReviewedCarriedPallet> carried_seed,
  std::optional<ReviewedWithdrawal> withdrawal_review)
{
  return std::make_shared<SimplePreDockTask>(
    std::move(runtime), std::move(sensors), std::move(task_snapshot), std::move(owner),
    std::move(reviewed), std::move(carried_seed), std::move(withdrawal_review));
}

}  // namespace tjy_forklift_bringup
