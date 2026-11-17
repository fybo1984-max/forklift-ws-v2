#include <exception>
#include <charconv>
#include <cstdint>
#include <iostream>
#include <string>
#include <memory>
#include <optional>
#include <stdexcept>

#include "tjy_forklift_hardware/owner_lease.hpp"

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_mission/mission_runtime_config.hpp"
#include "tjy_forklift_mission/mission_snapshot_store.hpp"

namespace
{

struct Arguments
{
  std::string vehicle_config;
  std::string mission_config;
  bool manual_reset{false};
  bool forks_clear{false};
  bool pallet_grounded{false};
  bool apply{false};
  bool expect_epoch_set{false};
  bool expect_revision_set{false};
  std::uint64_t expect_epoch{};
  std::uint64_t expect_revision{};
  bool empty_field_confirmed{false};
  bool empty_vehicle_confirmed{false};
  bool replace_existing{false};
  bool before_contact_confirmed{false};
  bool supported_transport_load_reviewed{false};
  bool resume_progress_set{false};
  std::uint32_t resume_action_progress{};
};

template<typename Integer>
bool parse_integer(const std::string & text, Integer * output)
{
  if (text.empty() || output == nullptr) {
    return false;
  }
  Integer value{};
  const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
  if (result.ec != std::errc{} || result.ptr != text.data() + text.size()) {
    return false;
  }
  *output = value;
  return true;
}

bool parse_arguments(int argc, char ** argv, Arguments * output)
{
  if (output == nullptr) {
    return false;
  }
  for (int index = 1; index < argc; ++index) {
    const std::string argument(argv[index]);
    const auto require_value = [&](std::string * target) {
        if (index + 1 >= argc || target == nullptr) {
          return false;
        }
        *target = argv[++index];
        return true;
      };
    if (argument == "--vehicle-config") {
      if (!require_value(&output->vehicle_config)) {return false;}
    } else if (argument == "--mission-config") {
      if (!require_value(&output->mission_config)) {return false;}
    } else if (argument == "--manual-pickup-reset") {
      output->manual_reset = true;
    } else if (argument == "--confirm-forks-clear") {
      output->forks_clear = true;
    } else if (argument == "--confirm-pallet-grounded-at-pickup") {
      output->pallet_grounded = true;
    } else if (argument == "--apply") {
      output->apply = true;
    } else if (argument == "--expect-epoch" || argument == "--expect-revision") {
      std::string value;
      auto * target = argument == "--expect-epoch" ?
        &output->expect_epoch : &output->expect_revision;
      if (!require_value(&value) || !parse_integer(value, target)) {return false;}
      if (argument == "--expect-epoch") {output->expect_epoch_set = true;}
      else {output->expect_revision_set = true;}
    } else if (argument == "--confirm-empty-field") {
      output->empty_field_confirmed = true;
    } else if (argument == "--confirm-empty-vehicle") {
      output->empty_vehicle_confirmed = true;
    } else if (argument == "--replace-existing") {
      output->replace_existing = true;
    } else if (argument == "--confirm-before-contact") {
      output->before_contact_confirmed = true;
    } else if (argument == "--confirm-supported-load") {
      output->supported_transport_load_reviewed = true;
    } else if (argument == "--resume-action-progress") {
      std::string value;
      if (!require_value(&value) ||
        !parse_integer(value, &output->resume_action_progress))
      {
        return false;
      }
      output->resume_progress_set = true;
    } else {
      return false;
    }
  }
  if (output->manual_reset) {
    return !output->vehicle_config.empty() && !output->mission_config.empty() &&
      !output->empty_field_confirmed && !output->replace_existing &&
      !output->supported_transport_load_reviewed &&
      !output->before_contact_confirmed && !output->resume_progress_set &&
      (!output->apply || (output->forks_clear && output->empty_vehicle_confirmed &&
      output->pallet_grounded && output->expect_epoch_set && output->expect_revision_set));
  }
  if (output->forks_clear || output->pallet_grounded || output->apply) {return false;}
  if ((output->expect_epoch_set || output->expect_revision_set) &&
    !output->supported_transport_load_reviewed) {return false;}
  if (output->supported_transport_load_reviewed &&
    (!output->expect_epoch_set || !output->expect_revision_set)) {return false;}
  const bool initialize = output->empty_field_confirmed &&
    output->empty_vehicle_confirmed && !output->before_contact_confirmed &&
    !output->resume_progress_set && !output->supported_transport_load_reviewed;
  const bool recover = output->before_contact_confirmed &&
    output->resume_progress_set && !output->empty_field_confirmed &&
    !output->empty_vehicle_confirmed && !output->replace_existing;
  return !output->vehicle_config.empty() && !output->mission_config.empty() &&
         (initialize || recover);
}

void print_usage()
{
  std::cerr <<
    "用法: forklift_mission_initialize --vehicle-config 文件 --mission-config 文件 "
    "--confirm-empty-field --confirm-empty-vehicle [--replace-existing]\n"
    "或: forklift_mission_initialize --vehicle-config 文件 --mission-config 文件 "
    "--confirm-before-contact --resume-action-progress 已完成动作数\n"
    "放货入位前补高异常经现场确认载货平稳后，另加 --confirm-supported-load "
    "--expect-epoch N --expect-revision N，重新核验原绝对运输高度\n"
    "或: 同上配置参数 --manual-pickup-reset（默认仅预览）\n"
    "写入另加 --apply --expect-epoch N --expect-revision N --confirm-forks-clear "
    "--confirm-empty-vehicle --confirm-pallet-grounded-at-pickup\n";
}

}  // namespace

int main(int argc, char ** argv)
{
  Arguments arguments;
  if (!parse_arguments(argc, argv, &arguments)) {
    print_usage();
    return 2;
  }

  try {
    const auto runtime = tjy_forklift_config::load_runtime_configuration(
      arguments.vehicle_config, arguments.mission_config);
    auto cycle = tjy_forklift_mission::MissionCycle(
      tjy_forklift_mission::make_mission_plan(runtime.mission));
    const tjy_forklift_mission::MissionSnapshotStore store(
      runtime.mission.runtime.snapshot_path);
    // 预览仅原子读取，不占用车辆；所有实际写入共用快照会话锁和既有Owner排他锁。
    // Owner lease只锁本机文件，不打开CAN，维护期间禁止同时启动车辆输出。
    std::unique_ptr<tjy_forklift_mission::MissionSnapshotWriteLock> snapshot_lock;
    std::optional<tjy_forklift_hardware::DualCanOwnerLease> owner_lease;
    if (!arguments.manual_reset || arguments.apply) {
      snapshot_lock = std::make_unique<tjy_forklift_mission::MissionSnapshotWriteLock>(store.path());
      std::string error;
      owner_lease = tjy_forklift_hardware::DualCanOwnerLease::try_acquire(
        runtime.vehicle.can.owner_lock_directory, runtime.vehicle.can.steering.interface,
        runtime.vehicle.can.drive_lift.interface, &error);
      if (!owner_lease.has_value()) {throw std::runtime_error(error);}
    }
    if (arguments.manual_reset) {
      const auto loaded = store.load();
      if (!loaded.snapshot.has_value()) {throw std::runtime_error(loaded.detail);}
      const auto & before = *loaded.snapshot;
      if ((arguments.expect_epoch_set && before.task_epoch != arguments.expect_epoch) ||
        (arguments.expect_revision_set && before.revision != arguments.expect_revision))
      {
        throw std::runtime_error("快照版本已变化，须重新预览；任务未修改");
      }
      if (!cycle.restore(before) || !cycle.confirm_manual_pickup_reset(
          arguments.apply ? arguments.forks_clear : true,
          arguments.apply ? arguments.empty_vehicle_confirmed : true,
          arguments.apply ? arguments.pallet_grounded : true))
      {
        throw std::runtime_error("当前快照不支持人工退叉复位；需已退叉空载且托盘放回取货位，阶段须为取货中断或紧接取货的运输起点");
      }
      const auto after = cycle.snapshot();
      std::cout << "原快照 epoch=" << before.task_epoch << " revision=" << before.revision
                << " step=" << before.current_step << " action=" << before.action_progress
                << "\n拟恢复到取货步骤 step=" << after.current_step
                << " action=0、empty、reversible；epoch=" << after.task_epoch
                << " revision=" << after.revision << "；此前放货及禁行记录保留。\n";
      if (!arguments.apply) {
        std::cout << "仅预览；未确认物理状态，未写入快照，未打开CAN。\n";
        return 0;
      }
      const auto backup_path = store.manual_reset_backup_path(before);
      const auto committed = store.save_manual_reset(before, after);
      if (committed.status != tjy_forklift_mission::SnapshotSaveStatus::kCommitted) {
        std::cerr << "恢复提交异常，禁止自动重试；请核对当前快照和备份："
                  << backup_path << "；" << committed.detail << '\n';
        return 1;
      }
      std::cout << "人工退叉复位已保存，备份：" << backup_path
                << "；未启动任务或车辆。\n";
      return 0;
    }
    if (arguments.before_contact_confirmed) {
      const auto loaded = store.load();
      if (loaded.status != tjy_forklift_mission::SnapshotLoadStatus::kLoaded ||
        !loaded.snapshot.has_value())
      {
        std::cerr << "拒绝恢复Mission快照: " << loaded.detail << '\n';
        return 1;
      }
      if (arguments.supported_transport_load_reviewed &&
        (loaded.snapshot->task_epoch != arguments.expect_epoch ||
        loaded.snapshot->revision != arguments.expect_revision ||
        loaded.snapshot->recovery_boundary !=
        tjy_forklift_mission::RecoveryBoundary::kLiftInProgress ||
        !loaded.snapshot->carried_pallet_geometry.has_value()))
      {
        std::cerr << "拒绝载货补高复核：快照版本、升降边界或已测托盘几何不匹配\n";
        return 1;
      }
      if (!cycle.restore(*loaded.snapshot) ||
        !cycle.confirm_before_contact_recovery(arguments.resume_action_progress,
          arguments.supported_transport_load_reviewed))
      {
        std::cerr <<
          "拒绝恢复Mission快照：检查点或实物复核不匹配，装卸接触及降叉后的边界禁止清除\n";
        return 1;
      }
      auto after = cycle.snapshot();
      if (after.load_state == tjy_forklift_mission::MissionLoadState::kLoaded) {
        after.carried_pallet_geometry = loaded.snapshot->carried_pallet_geometry;
      }
      const auto recovered = arguments.supported_transport_load_reviewed ?
        store.save_manual_reset(*loaded.snapshot, after) : store.save(after);
      if (recovered.status != tjy_forklift_mission::SnapshotSaveStatus::kCommitted) {
        std::cerr << "恢复Mission快照写入失败: " << recovered.detail << '\n';
        return 1;
      }
      std::cout << "Mission已恢复当前动作检查点；下次启动从该动作继续。\n";
      return 0;
    }
    // 新一轮空场任务仍要求空场、空载两项现场确认；replace只选择已有的
    // 同目录原子替换能力，不允许运动进程内隐式清除历史任务状态。
    const auto result = arguments.replace_existing ?
      store.save(cycle.snapshot()) : store.save_if_absent(cycle.snapshot());
    if (result.status != tjy_forklift_mission::SnapshotSaveStatus::kCommitted) {
      std::cerr << "拒绝初始化Mission快照: " << result.detail << '\n';
      return 1;
    }
    std::cout << (arguments.replace_existing ?
      "Mission新一轮空场任务已原子初始化；" :
      "Mission首次空场任务已原子初始化；") <<
      "车辆位置不被假定，首个动作是前往1号位取货。\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "Mission初始化失败: " << error.what() << '\n';
  } catch (...) {
    std::cerr << "Mission初始化失败: 未知错误\n";
  }
  return 1;
}
