cmake_minimum_required(VERSION 3.8)
project(tjy_forklift_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tjy_forklift_config REQUIRED)
find_package(tjy_forklift_docking REQUIRED)
find_package(tjy_forklift_hardware REQUIRED)
find_package(tjy_forklift_interfaces REQUIRED)
find_package(tjy_forklift_mission REQUIRED)
find_package(tjy_forklift_sensors REQUIRED)
find_package(yaml-cpp REQUIRED)

# Bringup只保留三个入口共用的薄层：现场记录解析、最小生产预检和键盘挪车。
# 旧八模块readiness、Coordinator和另一套motion runtime已删除。
add_library(${PROJECT_NAME}_core
  src/keyboard_teleop_core.cpp
  src/keyboard_teleop_runner.cpp
  src/live_test_envelope_record.cpp
  src/production_preflight.cpp
  src/simple_task_executor.cpp
  src/simple_task_plan.cpp)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME}_core
  geometry_msgs tjy_forklift_config tjy_forklift_docking tjy_forklift_hardware
  tjy_forklift_mission tjy_forklift_sensors)
target_link_libraries(${PROJECT_NAME}_core yaml-cpp)

add_library(${PROJECT_NAME}_task_runtime
  src/simple_pre_dock_task_node.cpp)
target_compile_features(${PROJECT_NAME}_task_runtime PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_task_runtime PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_task_runtime PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME}_task_runtime
  lifecycle_msgs nav2_msgs nav_msgs rclcpp rclcpp_action tf2_ros tjy_forklift_config
  tjy_forklift_docking tjy_forklift_hardware tjy_forklift_interfaces
  tjy_forklift_mission)
target_link_libraries(${PROJECT_NAME}_task_runtime ${PROJECT_NAME}_core)

add_executable(forklift_minimal_motion_runtime src/minimal_motion_runtime_node_main.cpp)
target_compile_features(forklift_minimal_motion_runtime PRIVATE cxx_std_17)
target_compile_options(forklift_minimal_motion_runtime PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(forklift_minimal_motion_runtime
  ament_index_cpp rclcpp tjy_forklift_config tjy_forklift_hardware)
target_link_libraries(forklift_minimal_motion_runtime ${PROJECT_NAME}_core)
target_link_libraries(forklift_minimal_motion_runtime ${PROJECT_NAME}_task_runtime)

add_executable(forklift_keyboard_teleop src/keyboard_teleop_main.cpp)
target_compile_features(forklift_keyboard_teleop PRIVATE cxx_std_17)
target_compile_options(forklift_keyboard_teleop PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(forklift_keyboard_teleop
  ament_index_cpp tjy_forklift_config tjy_forklift_hardware)
target_link_libraries(forklift_keyboard_teleop ${PROJECT_NAME}_core)

install(TARGETS ${PROJECT_NAME}_core ${PROJECT_NAME}_task_runtime
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS forklift_minimal_motion_runtime forklift_keyboard_teleop
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  geometry_msgs lifecycle_msgs nav2_msgs nav_msgs rclcpp rclcpp_action tjy_forklift_config
  tjy_forklift_docking tjy_forklift_hardware tjy_forklift_interfaces
  tjy_forklift_mission tjy_forklift_sensors tf2_ros yaml-cpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(tjy_forklift_safety REQUIRED)
  ament_add_gtest(test_transfer_safety_pipeline test/test_transfer_safety_pipeline.cpp)
  target_link_libraries(test_transfer_safety_pipeline ${PROJECT_NAME}_core)
  ament_target_dependencies(test_transfer_safety_pipeline tjy_forklift_safety)
  target_compile_definitions(test_transfer_safety_pipeline PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml"
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml"
    TJY_MISSION_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/mission.yaml")
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_keyboard_teleop_core test/test_keyboard_teleop_core.cpp)
  target_link_libraries(test_keyboard_teleop_core ${PROJECT_NAME}_core)
  ament_add_gtest(test_production_preflight test/test_production_preflight.cpp)
  target_link_libraries(test_production_preflight ${PROJECT_NAME}_core)
  target_compile_definitions(test_production_preflight PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml"
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml"
    TJY_MISSION_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/mission.yaml")
  ament_add_gtest(test_simple_task_plan test/test_simple_task_plan.cpp)
  target_link_libraries(test_simple_task_plan ${PROJECT_NAME}_core)
  target_compile_definitions(test_simple_task_plan PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml"
    TJY_MISSION_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/mission.yaml")
  ament_add_gtest(test_simple_task_executor test/test_simple_task_executor.cpp)
  target_link_libraries(test_simple_task_executor ${PROJECT_NAME}_core)
  target_compile_definitions(test_simple_task_executor PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml"
    TJY_MISSION_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/mission.yaml")
  ament_add_pytest_test(test_production_launch test/test_production_launch.py)
  ament_add_pytest_test(test_launch_graph_loads test/test_launch_graph_loads.py)
endif()

ament_package()
