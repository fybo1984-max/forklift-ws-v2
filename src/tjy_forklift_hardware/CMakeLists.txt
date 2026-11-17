cmake_minimum_required(VERSION 3.8)
project(tjy_forklift_hardware)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tjy_forklift_config REQUIRED)
find_package(tjy_forklift_interfaces REQUIRED)

add_library(${PROJECT_NAME}_protocol
  src/protocol.cpp
)
target_compile_features(${PROJECT_NAME}_protocol PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_protocol PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(${PROJECT_NAME}_offline
  src/candump.cpp
  src/role_verifier.cpp
)
target_compile_features(${PROJECT_NAME}_offline PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_offline PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_offline PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(${PROJECT_NAME}_ownership
  src/can_interface_setup.cpp
  src/can_owner_event_loop.cpp
  src/can_owner_core.cpp
  src/can_owner_send_session.cpp
  src/command_arbiter.cpp
  src/command_encoder.cpp
  src/drive_lift_group_scheduler.cpp
  src/feedback_router.cpp
  src/fork_height_controller.cpp
  src/hardware_runtime_config.cpp
  src/health_supervisor.cpp
  src/owner_lease.cpp
  src/parking_scheduler.cpp
  src/safety_gate_aggregator.cpp
  src/steering_target_scheduler.cpp
)
target_compile_features(${PROJECT_NAME}_ownership PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_ownership PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_ownership PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_ownership PUBLIC ${PROJECT_NAME}_protocol)
target_link_libraries(${PROJECT_NAME}_ownership PUBLIC
  tjy_forklift_config::tjy_forklift_config_runtime)

add_library(${PROJECT_NAME}_ros_adapter
  src/owner_docking_transfer_status_adapter.cpp
  src/parking_hold_request_inbox.cpp
  src/ros_owner_adapter.cpp
  src/safety_context_adapter.cpp
  src/set_fork_height_action_runtime.cpp
  src/set_fork_height_server_core.cpp
)
target_compile_features(${PROJECT_NAME}_ros_adapter PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_ros_adapter PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_ros_adapter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_ros_adapter tjy_forklift_interfaces)
target_link_libraries(${PROJECT_NAME}_ros_adapter ${PROJECT_NAME}_ownership)

add_library(${PROJECT_NAME}_socketcan
  src/authority_epoch_store.cpp
  src/can_owner_runtime.cpp
  src/can_owner_runtime_factory.cpp
  src/rtnetlink_can_monitor.cpp
  src/socketcan_transport.cpp
)
target_compile_features(${PROJECT_NAME}_socketcan PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_socketcan PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_socketcan PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_socketcan PUBLIC
  ${PROJECT_NAME}_ownership ${PROJECT_NAME}_protocol)

add_library(${PROJECT_NAME}_lifecycle
  src/can_owner_set_fork_height_backend.cpp
  src/can_owner_lifecycle_node.cpp
  src/set_fork_height_lifecycle_node.cpp
)
target_compile_features(${PROJECT_NAME}_lifecycle PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_lifecycle PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_lifecycle PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_lifecycle
  rclcpp rclcpp_action rclcpp_lifecycle tjy_forklift_interfaces)
target_link_libraries(${PROJECT_NAME}_lifecycle
  ${PROJECT_NAME}_ros_adapter ${PROJECT_NAME}_socketcan)

add_executable(forklift_can_owner_node src/can_owner_node_main.cpp)
target_compile_features(forklift_can_owner_node PRIVATE cxx_std_17)
target_compile_options(forklift_can_owner_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(forklift_can_owner_node ament_index_cpp rclcpp)
target_link_libraries(forklift_can_owner_node ${PROJECT_NAME}_lifecycle)
# 该目标只保留给源码级离线验证；生产安装只能由bringup中的
# forklift_minimal_motion_runtime构造双PCAN Owner，避免形成第二个正式入口。

add_executable(forklift_authority_epoch_provision
  src/authority_epoch_provision_main.cpp)
target_compile_features(forklift_authority_epoch_provision PRIVATE cxx_std_17)
target_compile_options(forklift_authority_epoch_provision PRIVATE
  -Wall -Wextra -Wpedantic)
ament_target_dependencies(forklift_authority_epoch_provision ament_index_cpp)
target_link_libraries(forklift_authority_epoch_provision
  ${PROJECT_NAME}_socketcan)

add_executable(tjy_can_role_verify src/can_role_verify_main.cpp)
target_compile_features(tjy_can_role_verify PRIVATE cxx_std_17)
target_compile_options(tjy_can_role_verify PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(tjy_can_role_verify ${PROJECT_NAME}_offline)

add_executable(forklift_can_interface_config src/can_interface_config_main.cpp)
target_compile_features(forklift_can_interface_config PRIVATE cxx_std_17)
target_compile_options(forklift_can_interface_config PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(forklift_can_interface_config ${PROJECT_NAME}_ownership)

install(TARGETS ${PROJECT_NAME}_protocol ${PROJECT_NAME}_offline
  ${PROJECT_NAME}_ownership ${PROJECT_NAME}_ros_adapter ${PROJECT_NAME}_socketcan
  ${PROJECT_NAME}_lifecycle
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS tjy_can_role_verify
  forklift_authority_epoch_provision forklift_can_interface_config
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(FILES systemd/forklift-pcan.service DESTINATION share/${PROJECT_NAME}/systemd)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  ament_index_cpp rclcpp rclcpp_action rclcpp_lifecycle tjy_forklift_interfaces)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_protocol test/test_protocol.cpp)
  target_link_libraries(test_protocol ${PROJECT_NAME}_protocol)
  ament_add_gtest(test_candump test/test_candump.cpp)
  target_link_libraries(test_candump ${PROJECT_NAME}_offline)
  ament_add_gtest(test_role_verifier test/test_role_verifier.cpp)
  target_link_libraries(test_role_verifier ${PROJECT_NAME}_offline)
  ament_add_gtest(test_owner_lease test/test_owner_lease.cpp)
  target_link_libraries(test_owner_lease ${PROJECT_NAME}_ownership)
  ament_add_gtest(test_can_interface_setup test/test_can_interface_setup.cpp)
  target_link_libraries(test_can_interface_setup ${PROJECT_NAME}_ownership)
  target_compile_definitions(test_can_interface_setup PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml")
  ament_add_gtest(test_command_arbiter test/test_command_arbiter.cpp)
  target_link_libraries(test_command_arbiter ${PROJECT_NAME}_ownership)
  ament_add_gtest(test_parking_scheduler test/test_parking_scheduler.cpp)
  target_link_libraries(test_parking_scheduler ${PROJECT_NAME}_ownership)
  ament_add_gtest(test_health_supervisor test/test_health_supervisor.cpp)
  target_link_libraries(test_health_supervisor ${PROJECT_NAME}_ownership)
  ament_add_gtest(test_safety_gate_aggregator test/test_safety_gate_aggregator.cpp)
  target_link_libraries(test_safety_gate_aggregator ${PROJECT_NAME}_ownership)
  ament_add_gtest(test_can_owner_core test/test_can_owner_core.cpp)
  target_link_libraries(test_can_owner_core ${PROJECT_NAME}_ownership)
  ament_add_gtest(test_can_owner_send_session test/test_can_owner_send_session.cpp)
  target_link_libraries(test_can_owner_send_session ${PROJECT_NAME}_ownership)
  ament_add_gtest(test_can_owner_event_loop test/test_can_owner_event_loop.cpp)
  target_link_libraries(test_can_owner_event_loop ${PROJECT_NAME}_ownership)
  ament_add_gtest(test_hardware_runtime_config test/test_hardware_runtime_config.cpp)
  target_link_libraries(test_hardware_runtime_config ${PROJECT_NAME}_ownership)
  target_compile_definitions(test_hardware_runtime_config PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml")
  ament_add_gtest(test_ros_owner_adapter test/test_ros_owner_adapter.cpp)
  target_link_libraries(test_ros_owner_adapter ${PROJECT_NAME}_ros_adapter)
  ament_add_gtest(test_owner_docking_transfer_status_adapter
    test/test_owner_docking_transfer_status_adapter.cpp)
  target_link_libraries(test_owner_docking_transfer_status_adapter
    ${PROJECT_NAME}_ros_adapter)
  target_compile_definitions(test_owner_docking_transfer_status_adapter PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml")
  ament_add_gtest(test_parking_hold_request_inbox
    test/test_parking_hold_request_inbox.cpp)
  target_link_libraries(test_parking_hold_request_inbox
    ${PROJECT_NAME}_ros_adapter)
  ament_add_gtest(test_set_fork_height_server_core
    test/test_set_fork_height_server_core.cpp)
  target_link_libraries(test_set_fork_height_server_core
    ${PROJECT_NAME}_ros_adapter)
  target_compile_definitions(test_set_fork_height_server_core PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml")
  ament_add_gtest(test_set_fork_height_action_runtime
    test/test_set_fork_height_action_runtime.cpp)
  target_link_libraries(test_set_fork_height_action_runtime
    ${PROJECT_NAME}_ros_adapter)
  target_compile_definitions(test_set_fork_height_action_runtime PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml")
  ament_add_gtest(test_set_fork_height_lifecycle_node
    test/test_set_fork_height_lifecycle_node.cpp)
  target_link_libraries(test_set_fork_height_lifecycle_node
    ${PROJECT_NAME}_lifecycle)
  ament_target_dependencies(test_set_fork_height_lifecycle_node
    rclcpp rclcpp_lifecycle)
  target_compile_definitions(test_set_fork_height_lifecycle_node PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml"
    TJY_MISSION_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/mission.yaml")
  ament_add_gtest(test_safety_context_adapter test/test_safety_context_adapter.cpp)
  target_link_libraries(test_safety_context_adapter ${PROJECT_NAME}_ros_adapter)
  ament_add_gtest(test_socketcan_transport test/test_socketcan_transport.cpp)
  target_link_libraries(test_socketcan_transport ${PROJECT_NAME}_socketcan)
  ament_add_gtest(test_rtnetlink_can_monitor test/test_rtnetlink_can_monitor.cpp)
  target_link_libraries(test_rtnetlink_can_monitor ${PROJECT_NAME}_socketcan)
  ament_add_gtest(test_can_owner_runtime test/test_can_owner_runtime.cpp)
  target_link_libraries(test_can_owner_runtime ${PROJECT_NAME}_socketcan)
  ament_add_gtest(test_authority_epoch_store test/test_authority_epoch_store.cpp)
  target_link_libraries(test_authority_epoch_store ${PROJECT_NAME}_socketcan)
  ament_add_gtest(test_can_owner_runtime_factory
    test/test_can_owner_runtime_factory.cpp)
  target_link_libraries(test_can_owner_runtime_factory
    ${PROJECT_NAME}_socketcan)
  target_compile_definitions(test_can_owner_runtime_factory PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml")
  ament_add_gtest(test_can_owner_lifecycle_node
    test/test_can_owner_lifecycle_node.cpp)
  target_link_libraries(test_can_owner_lifecycle_node
    ${PROJECT_NAME}_lifecycle)
  ament_target_dependencies(test_can_owner_lifecycle_node
    rclcpp rclcpp_lifecycle)
  target_compile_definitions(test_can_owner_lifecycle_node PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml")
  ament_add_gtest(test_feedback_router test/test_feedback_router.cpp)
  target_link_libraries(test_feedback_router ${PROJECT_NAME}_ownership)
  ament_add_gtest(test_drive_lift_group_scheduler test/test_drive_lift_group_scheduler.cpp)
  target_link_libraries(test_drive_lift_group_scheduler ${PROJECT_NAME}_ownership)
  ament_add_gtest(test_fork_height_controller test/test_fork_height_controller.cpp)
  target_link_libraries(test_fork_height_controller ${PROJECT_NAME}_ownership)
  ament_add_gtest(test_command_encoder test/test_command_encoder.cpp)
  target_link_libraries(test_command_encoder ${PROJECT_NAME}_ownership)
  ament_add_gtest(test_steering_target_scheduler test/test_steering_target_scheduler.cpp)
  target_link_libraries(test_steering_target_scheduler ${PROJECT_NAME}_ownership)
endif()

ament_package()
