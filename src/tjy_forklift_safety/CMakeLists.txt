cmake_minimum_required(VERSION 3.8)
project(tjy_forklift_safety)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tjy_forklift_config REQUIRED)
find_package(tjy_forklift_interfaces REQUIRED)
find_package(tjy_forklift_sensors REQUIRED)

add_library(${PROJECT_NAME}_core
  src/near_field_guard.cpp
  src/olei_scan_adapter.cpp
  src/target_pallet_filter.cpp
  src/safety_readiness.cpp
  src/safety_gate_runtime.cpp
)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_core
  builtin_interfaces geometry_msgs sensor_msgs tjy_forklift_interfaces)
target_link_libraries(${PROJECT_NAME}_core
  tjy_forklift_config::tjy_forklift_config_runtime
  tjy_forklift_sensors::tjy_forklift_sensors_config)

# Lifecycle wiring remains inert until explicitly configured and activated.
add_library(${PROJECT_NAME}_lifecycle
  src/safety_gate_lifecycle_node.cpp
)
target_compile_features(${PROJECT_NAME}_lifecycle PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_lifecycle PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_lifecycle PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_lifecycle
  geometry_msgs lifecycle_msgs rclcpp rclcpp_lifecycle sensor_msgs tjy_forklift_interfaces)
target_link_libraries(${PROJECT_NAME}_lifecycle ${PROJECT_NAME}_core)

add_executable(forklift_near_field_safety_node
  src/safety_gate_node_main.cpp)
target_compile_features(forklift_near_field_safety_node PUBLIC cxx_std_17)
target_compile_options(forklift_near_field_safety_node PRIVATE
  -Wall -Wextra -Wpedantic)
ament_target_dependencies(forklift_near_field_safety_node
  ament_index_cpp rclcpp)
target_link_libraries(forklift_near_field_safety_node
  ${PROJECT_NAME}_lifecycle)

install(TARGETS ${PROJECT_NAME}_core ${PROJECT_NAME}_lifecycle
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS forklift_near_field_safety_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  ament_index_cpp builtin_interfaces geometry_msgs lifecycle_msgs rclcpp rclcpp_lifecycle sensor_msgs tjy_forklift_config
  tjy_forklift_interfaces tjy_forklift_sensors)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_near_field_guard test/test_near_field_guard.cpp)
  target_link_libraries(test_near_field_guard ${PROJECT_NAME}_core)

  ament_add_gtest(test_olei_scan_adapter test/test_olei_scan_adapter.cpp)
  target_link_libraries(test_olei_scan_adapter ${PROJECT_NAME}_core)
  target_compile_definitions(test_olei_scan_adapter PRIVATE
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml"
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml")

  ament_add_gtest(test_target_pallet_filter test/test_target_pallet_filter.cpp)
  target_link_libraries(test_target_pallet_filter ${PROJECT_NAME}_core)
  target_compile_definitions(test_target_pallet_filter PRIVATE
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml"
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml"
    TJY_MISSION_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/mission.yaml")

  ament_add_gtest(test_safety_gate_runtime test/test_safety_gate_runtime.cpp)
  target_link_libraries(test_safety_gate_runtime ${PROJECT_NAME}_core)

  ament_add_gtest(test_safety_readiness test/test_safety_readiness.cpp)
  target_link_libraries(test_safety_readiness ${PROJECT_NAME}_core)
  target_compile_definitions(test_safety_readiness PRIVATE
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml")

  ament_add_gtest(test_safety_readiness_ros
    test/test_safety_readiness_ros.cpp)
  target_link_libraries(test_safety_readiness_ros
    ${PROJECT_NAME}_lifecycle)

  ament_add_gtest(test_safety_gate_lifecycle_config
    test/test_safety_gate_lifecycle_config.cpp)
  target_link_libraries(test_safety_gate_lifecycle_config
    ${PROJECT_NAME}_lifecycle)
  target_compile_definitions(test_safety_gate_lifecycle_config PRIVATE
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml"
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml"
    TJY_MISSION_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/mission.yaml")

  ament_add_pytest_test(test_near_field_safety_launch
    test/test_near_field_safety_launch.py)
endif()

ament_package()
