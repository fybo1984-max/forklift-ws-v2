cmake_minimum_required(VERSION 3.8)
project(tjy_forklift_docking)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tjy_forklift_config REQUIRED)
find_package(tjy_forklift_interfaces REQUIRED)
find_package(tjy_forklift_sensors REQUIRED)

# Docking只保留可复用的动作原语。流程顺序由唯一简单任务执行器管理，
# 不再安装第二套supervisor、action dispatcher或lifecycle节点。
add_library(${PROJECT_NAME}_core
  src/constrained_retreat_executor.cpp
  src/docking_action_contract.cpp
  src/docking_task_profile.cpp
  src/insertion_evidence_fusion.cpp
  src/precision_dock_motion_controller.cpp
  src/precision_dock_server_core.cpp
  src/precision_observation_identity_binder.cpp
  src/station_pivot_controller.cpp)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_core
  tjy_forklift_config::tjy_forklift_config_runtime)
ament_target_dependencies(${PROJECT_NAME}_core
  geometry_msgs nav_msgs tjy_forklift_interfaces tjy_forklift_sensors)

install(TARGETS ${PROJECT_NAME}_core
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  geometry_msgs nav_msgs tjy_forklift_config tjy_forklift_interfaces
  tjy_forklift_sensors)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(test_name IN ITEMS
      docking_action_contract
      docking_task_profile
      precision_observation_identity_binder
      precision_dock_server_core
      precision_dock_motion_controller
      insertion_evidence_fusion
      constrained_retreat_executor
      station_pivot_controller)
    ament_add_gtest(test_${test_name} test/test_${test_name}.cpp)
    target_link_libraries(test_${test_name} ${PROJECT_NAME}_core)
  endforeach()
  target_compile_definitions(test_docking_task_profile PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml"
    TJY_MISSION_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/mission.yaml")
  foreach(test_name IN ITEMS
      precision_observation_identity_binder
      precision_dock_server_core
      precision_dock_motion_controller
      insertion_evidence_fusion)
    target_compile_definitions(test_${test_name} PRIVATE
      TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml"
      TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml"
      TJY_MISSION_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/mission.yaml")
  endforeach()
  foreach(test_name IN ITEMS constrained_retreat_executor station_pivot_controller)
    target_compile_definitions(test_${test_name} PRIVATE
      TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml"
      TJY_MISSION_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/mission.yaml")
  endforeach()
endif()

ament_package()
