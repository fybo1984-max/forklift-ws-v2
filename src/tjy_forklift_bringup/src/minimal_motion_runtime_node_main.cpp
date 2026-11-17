#include <exception>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>

#include "tjy_forklift_bringup/production_preflight.hpp"
#include "tjy_forklift_bringup/simple_task_node.hpp"
#include "tjy_forklift_bringup/simple_task_plan.hpp"
#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_hardware/can_owner_lifecycle_node.hpp"
#include "tjy_forklift_hardware/can_owner_runtime_factory.hpp"
#include "tjy_forklift_hardware/hardware_runtime_config.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"
#include "tjy_forklift_mission/mission_snapshot_store.hpp"

int main(int argc, char ** argv)
{
  try {
    const bool preflight_only = argc >= 2 &&
      std::string(argv[1]) == "--preflight-only";
    const int envelope_index = preflight_only ? 2 : 1;
    const int ros_arguments_index = envelope_index + 1;
    if (argc <= envelope_index) {
      std::cerr << "用法: forklift_minimal_motion_runtime [--preflight-only] 现场记录.yaml\n";
      return 2;
    }
    if (argc > ros_arguments_index &&
      std::string(argv[ros_arguments_index]) != "--ros-args")
    {
      std::cerr << "最小Owner入口只接受标准--ros-args参数\n";
      return 2;
    }

    const auto config_share =
      ament_index_cpp::get_package_share_directory("tjy_forklift_config");
    const std::filesystem::path envelope_path(argv[envelope_index]);
    if (preflight_only) {
      return tjy_forklift_bringup::run_authorized_minimal_navigation_start(
        config_share, envelope_path,
        [](const auto &, const auto &) {
          std::cout << "最小导航链预检通过；未创建ROS图、未打开CAN\n";
          return 0;
        }, std::cerr);
    }

    std::vector<char *> ros_arguments;
    ros_arguments.push_back(argv[0]);
    for (int index = ros_arguments_index; index < argc; ++index) {
      ros_arguments.push_back(argv[index]);
    }
    return tjy_forklift_bringup::run_authorized_minimal_navigation_start(
      config_share, envelope_path,
      [ros_arguments = std::move(ros_arguments), config_share, envelope_path](
        const tjy_forklift_config::RuntimeConfiguration & runtime,
        const auto &) mutable
      {
        // 在读快照及创建Owner之前排除维护写入；持有至两个执行线程均退出。
        const tjy_forklift_mission::MissionSnapshotWriteLock mission_write_lock(
          runtime.mission.runtime.snapshot_path);
        const auto recovery_record = tjy_forklift_bringup::load_live_test_envelope_record(
          envelope_path);
        int ros_argc = static_cast<int>(ros_arguments.size());
        rclcpp::init(ros_argc, ros_arguments.data());
        const auto hardware =
          tjy_forklift_hardware::make_hardware_runtime_config(runtime.vehicle);
        auto owner = std::make_shared<tjy_forklift_hardware::CanOwnerLifecycleNode>(
          hardware, tjy_forklift_hardware::try_open_linux_can_owner_runtime);
        auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(
          (std::filesystem::path(config_share) / "config" / "sensors.yaml").string());
        auto task = tjy_forklift_bringup::make_simple_task_node(
          runtime, std::move(sensors),
          tjy_forklift_bringup::load_simple_task_snapshot(runtime), owner,
          recovery_record.pickup_retreat_resume, recovery_record.carried_pallet_seed,
          recovery_record.withdrawal_resume);

        // Owner与唯一任务执行器同进程，使装卸动作能绑定Owner物理反馈；这里没有
        // 恢复旧Docking/Mission监督器。Owner独占执行线程，避免任务回调干扰3 ms循环。
        rclcpp::executors::SingleThreadedExecutor owner_executor;
        owner_executor.add_node(owner->get_node_base_interface());
        rclcpp::executors::SingleThreadedExecutor task_executor;
        task_executor.add_node(task);
        std::exception_ptr owner_failure;
        std::thread owner_thread([&owner_executor, &owner_failure]() {
          try {
            owner_executor.spin();
          } catch (...) {
            owner_failure = std::current_exception();
            rclcpp::shutdown();
          }
        });
        try {
          task_executor.spin();
        } catch (...) {
          owner_executor.cancel();
          if (owner_thread.joinable()) {owner_thread.join();}
          throw;
        }
        owner_executor.cancel();
        if (owner_thread.joinable()) {owner_thread.join();}
        if (owner_failure) {std::rethrow_exception(owner_failure);}
        rclcpp::shutdown();
        return 0;
      }, std::cerr);
  } catch (const std::exception & error) {
    std::cerr << "最小Owner入口启动失败: " << error.what() << '\n';
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 2;
  }
}
