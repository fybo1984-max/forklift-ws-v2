#include "tjy_forklift_bringup/production_preflight.hpp"
#include "tjy_forklift_bringup/simple_task_executor.hpp"
#include "tjy_forklift_docking/insertion_evidence_fusion.hpp"

#include <filesystem>
#include <stdexcept>

namespace tjy_forklift_bringup
{
namespace
{

void require_attended_record(
  ProductionPreflightResult * output, const LiveTestEnvelopeRecord & envelope)
{
  if (output == nullptr) {return;}
  if (envelope.scope != LiveTestScope::kProduction) {
    output->issues.emplace_back("现场记录scope不是production");
  }
  if (!envelope.explicitly_approved || !envelope.single_writer_verified ||
    !envelope.operator_attending_estop || !envelope.rollback_point_recorded ||
    envelope.revision == 0U)
  {
    output->issues.emplace_back("本次有人值守现场记录不完整");
  }
}

}  // namespace

ProductionPreflightResult evaluate_minimal_navigation_preflight(
  const tjy_forklift_config::RuntimeConfiguration & runtime,
  const tjy_forklift_sensors::SensorConfiguration & sensors,
  const LiveTestEnvelopeRecord & envelope)
{
  ProductionPreflightResult output;
  const auto require = [&output](bool condition, const char * issue) {
      if (!condition) {output.issues.emplace_back(issue);}
    };
  const auto & vehicle = runtime.vehicle;
  const auto & mission = runtime.mission;

  require_attended_record(&output, envelope);
  require(vehicle.can.owner_runtime.enabled, "唯一CAN Owner未启用");
  require(vehicle.can.owner_runtime.field_acceptance_accepted, "双PCAN现场核验未通过");
  require(vehicle.can.policy.sole_writer_required, "唯一CAN写入者策略未启用");
  require(vehicle.can.policy.bus_off_or_send_failure_enters_safe_hold,
    "BUS-OFF/发送失败未保持PARK");
  require(!vehicle.can.policy.safe_hold_exits_process, "安全保持不得退出进程");
  require(sensors.c32.driver_runtime.enabled, "C32驱动未启用");
  require(sensors.c32.pointcloud_to_scan.enabled, "C32扫描投影未启用");
  require(sensors.h30_imu.serial_runtime.enabled, "H30接收链未启用");
  require(sensors.olei_near_field.field_acceptance_accepted &&
    sensors.olei_near_field.udp_runtime.enabled, "三台OLEI接收链未启用");
  require(mission.bringup_runtime.safety_field_acceptance_accepted,
    "近场Safety未启用");
  require(mission.localization.field_acceptance_accepted, "Cartographer定位未启用");
  require(mission.navigation.field_acceptance_accepted, "Nav2导航未启用");
  require(mission.navigation.keepout.enabled &&
    mission.navigation.keepout.station_2_polygon.size() >= 3U &&
    mission.navigation.keepout.station_3_polygon.size() >= 3U,
    "2/3号托盘禁行区未配置");
  require(mission.failure_policy.parking_heartbeat_required_during_hold,
    "停车保持必须持续发送心跳");
  require(!mission.failure_policy.operational_hold_exits_process,
    "普通停车保持不得退出进程");
  require(std::filesystem::is_regular_file(
      vehicle.can.owner_runtime.authority_epoch_state_path),
    "Owner控制权状态文件不存在");

  if (envelope.pickup_retreat_resume.has_value() || envelope.carried_pallet_seed.has_value() ||
    envelope.withdrawal_resume.has_value()) {
    try {
      // Construct only the existing pure task policy. This consumes no durable
      // state and rejects stale/invalid review before real CAN is configured.
      const SimpleTaskExecutor reviewed(
        runtime, load_simple_task_snapshot(runtime), envelope.pickup_retreat_resume,
        envelope.carried_pallet_seed, envelope.withdrawal_resume);
      tjy_forklift_docking::InsertionEvidenceFusion fusion(
        tjy_forklift_docking::make_insertion_evidence_config(runtime.vehicle, runtime.mission, sensors));
      const auto restored = reviewed.snapshot();
      if (!restored.carried_pallet_geometry.has_value()) {
        throw std::invalid_argument("载货复核缺少已测托盘几何");
      }
      const auto & evidence = *restored.carried_pallet_geometry;
      geometry_msgs::msg::Pose2D face;
      face.x = evidence.face_x_m;
      face.y = evidence.face_y_m;
      face.theta = evidence.face_yaw_rad;
      if (!fusion.set_lifecycle_active(true, {}) || !fusion.restore_carried_target(
          restored.task_epoch, evidence.insertion_action_token, face))
      {
        throw std::invalid_argument("取货复核缺少一致的已测托盘相对几何");
      }
      if (envelope.withdrawal_resume.has_value() && restored.action_progress == 5U) {
        tjy_forklift_docking::InsertionEvidenceFusion::Goal goal;
        goal.mission_epoch = restored.task_epoch;
        goal.action_token = reviewed.current_command().action_token;
        goal.station_id = "station_" + std::to_string(reviewed.current_command().station_id);
        goal.maneuver = goal.MANEUVER_WITHDRAW;
        goal.target_pose.header.frame_id = runtime.mission.frame_id;
        if (!fusion.bind_goal(goal, 1U, true, {}) ||
          !fusion.restore_withdrawal_checkpoint(envelope.withdrawal_resume->completed_m,
            envelope.withdrawal_resume->current_face))
        {
          throw std::invalid_argument("抽叉复核的测量几何或剩余行程不一致");
        }
      }
    } catch (const std::exception & error) {
      output.issues.emplace_back(std::string("取货退离复核未通过: ") + error.what());
    }
  }
  output.accepted = output.issues.empty();
  return output;
}

ProductionPreflightResult evaluate_keyboard_teleop_preflight(
  const tjy_forklift_config::RuntimeConfiguration & runtime,
  const LiveTestEnvelopeRecord & envelope)
{
  ProductionPreflightResult output;
  const auto require = [&output](bool condition, const char * issue) {
      if (!condition) {output.issues.emplace_back(issue);}
    };
  const auto & vehicle = runtime.vehicle;

  require_attended_record(&output, envelope);
  require(vehicle.can.owner_runtime.enabled, "唯一CAN Owner未启用");
  require(vehicle.can.owner_runtime.field_acceptance_accepted, "双PCAN现场核验未通过");
  require(vehicle.can.policy.sole_writer_required, "唯一CAN写入者策略未启用");
  require(vehicle.can.policy.bus_off_or_send_failure_enters_safe_hold,
    "BUS-OFF/发送失败未保持PARK");
  require(!vehicle.can.policy.safe_hold_exits_process, "安全保持不得退出进程");
  require(runtime.mission.failure_policy.parking_heartbeat_required_during_hold,
    "停车保持必须持续发送心跳");
  require(std::filesystem::is_regular_file(
      vehicle.can.owner_runtime.authority_epoch_state_path),
    "Owner控制权状态文件不存在");

  output.accepted = output.issues.empty();
  return output;
}

int run_authorized_minimal_navigation_start(
  const std::filesystem::path & config_share,
  const std::optional<std::filesystem::path> & envelope_path,
  const AuthorizedRuntimeStart & authorized_start,
  std::ostream & error)
{
  if (!envelope_path.has_value() || !authorized_start) {
    error << "最小生产链拒绝启动：缺少现场记录或Owner启动入口\n";
    return 2;
  }
  try {
    const auto envelope = load_live_test_envelope_record(*envelope_path);
    const auto runtime = tjy_forklift_config::load_runtime_configuration(
      (config_share / "config/vehicle.yaml").string(),
      (config_share / "config/mission.yaml").string());
    const auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(
      (config_share / "config/sensors.yaml").string());
    const auto result = evaluate_minimal_navigation_preflight(runtime, sensors, envelope);
    if (!result.accepted) {
      error << "最小生产链预检未通过:\n";
      for (const auto & issue : result.issues) {error << "- " << issue << '\n';}
      return 2;
    }
    return authorized_start(runtime, sensors);
  } catch (const std::exception & exception) {
    error << "最小生产链预检失败: " << exception.what() << '\n';
    return 2;
  }
}

int run_authorized_keyboard_teleop_start(
  const std::filesystem::path & config_share,
  const std::optional<std::filesystem::path> & envelope_path,
  const AuthorizedManualStart & authorized_start,
  std::ostream & error)
{
  if (!envelope_path.has_value() || !authorized_start) {
    error << "键盘挪车拒绝启动：缺少现场记录或Owner启动入口\n";
    return 2;
  }
  try {
    const auto envelope = load_live_test_envelope_record(*envelope_path);
    const auto runtime = tjy_forklift_config::load_runtime_configuration(
      (config_share / "config/vehicle.yaml").string(),
      (config_share / "config/mission.yaml").string());
    const auto result = evaluate_keyboard_teleop_preflight(runtime, envelope);
    if (!result.accepted) {
      error << "键盘挪车预检未通过:\n";
      for (const auto & issue : result.issues) {error << "- " << issue << '\n';}
      return 2;
    }
    return authorized_start(runtime);
  } catch (const std::exception & exception) {
    error << "键盘挪车预检失败: " << exception.what() << '\n';
    return 2;
  }
}

}  // namespace tjy_forklift_bringup
