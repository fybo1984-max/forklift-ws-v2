cmake_minimum_required(VERSION 3.8)
project(tjy_forklift_navigation)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tjy_forklift_config REQUIRED)
find_package(tjy_forklift_interfaces REQUIRED)
find_package(tjy_forklift_sensors REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(${PROJECT_NAME}_core
  src/control_odometry_adapter.cpp
  src/keepout_mask_core.cpp
  src/navigation_readiness.cpp
  src/navigation_runtime_evidence.cpp
  src/twist_intent_adapter.cpp
)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_core
  geometry_msgs
  nav2_msgs
  nav_msgs
  tjy_forklift_interfaces
)

add_library(${PROJECT_NAME}_lifecycle
  src/control_odometry_lifecycle_node.cpp
  src/keepout_mask_lifecycle_node.cpp
  src/navigation_runtime_lifecycle_node.cpp
  src/twist_intent_lifecycle_node.cpp
)
target_compile_features(${PROJECT_NAME}_lifecycle PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_lifecycle PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_lifecycle PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_lifecycle PUBLIC
  diagnostic_msgs geometry_msgs lifecycle_msgs nav2_msgs nav_msgs rclcpp rclcpp_lifecycle
  sensor_msgs tf2_ros tjy_forklift_interfaces tjy_forklift_sensors)
target_link_libraries(${PROJECT_NAME}_lifecycle PUBLIC
  ${PROJECT_NAME}_core
  tjy_forklift_config::tjy_forklift_config_runtime)

add_library(tjy_forklift_hold_aware_progress_checker SHARED
  src/hold_aware_progress_checker.cpp)
target_compile_features(tjy_forklift_hold_aware_progress_checker PUBLIC cxx_std_17)
target_compile_options(tjy_forklift_hold_aware_progress_checker PRIVATE
  -Wall -Wextra -Wpedantic)
target_include_directories(tjy_forklift_hold_aware_progress_checker PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(tjy_forklift_hold_aware_progress_checker PUBLIC
  geometry_msgs nav2_core pluginlib rclcpp rclcpp_lifecycle
  tjy_forklift_interfaces)
pluginlib_export_plugin_description_file(nav2_core progress_checker_plugin.xml)

add_executable(forklift_control_odometry_node
  src/control_odometry_node_main.cpp)
target_compile_features(forklift_control_odometry_node PUBLIC cxx_std_17)
target_compile_options(forklift_control_odometry_node PRIVATE
  -Wall -Wextra -Wpedantic)
ament_target_dependencies(forklift_control_odometry_node PUBLIC
  ament_index_cpp rclcpp)
target_link_libraries(forklift_control_odometry_node PUBLIC
  ${PROJECT_NAME}_lifecycle)

add_executable(forklift_navigation_intent_node
  src/twist_intent_node_main.cpp)
target_compile_features(forklift_navigation_intent_node PUBLIC cxx_std_17)
target_compile_options(forklift_navigation_intent_node PRIVATE
  -Wall -Wextra -Wpedantic)
ament_target_dependencies(forklift_navigation_intent_node PUBLIC
  ament_index_cpp rclcpp tjy_forklift_sensors)
target_link_libraries(forklift_navigation_intent_node PUBLIC
  ${PROJECT_NAME}_lifecycle)

add_executable(forklift_navigation_runtime_node
  src/navigation_runtime_node_main.cpp)
target_compile_features(forklift_navigation_runtime_node PUBLIC cxx_std_17)
target_compile_options(forklift_navigation_runtime_node PRIVATE
  -Wall -Wextra -Wpedantic)
ament_target_dependencies(forklift_navigation_runtime_node PUBLIC
  ament_index_cpp rclcpp tjy_forklift_sensors)
target_link_libraries(forklift_navigation_runtime_node PUBLIC
  ${PROJECT_NAME}_lifecycle)

add_executable(forklift_keepout_mask_node src/keepout_mask_node_main.cpp)
target_compile_features(forklift_keepout_mask_node PUBLIC cxx_std_17)
target_compile_options(forklift_keepout_mask_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(forklift_keepout_mask_node PUBLIC ament_index_cpp rclcpp)
target_link_libraries(forklift_keepout_mask_node PUBLIC ${PROJECT_NAME}_lifecycle)

install(TARGETS ${PROJECT_NAME}_core ${PROJECT_NAME}_lifecycle
  tjy_forklift_hold_aware_progress_checker
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS
  forklift_control_odometry_node
  forklift_navigation_intent_node
  forklift_navigation_runtime_node
  forklift_keepout_mask_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY behavior_trees config launch
  DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  ament_index_cpp diagnostic_msgs geometry_msgs lifecycle_msgs nav2_core
  nav2_msgs nav_msgs pluginlib rclcpp rclcpp_lifecycle sensor_msgs tf2_ros
  tjy_forklift_config tjy_forklift_interfaces tjy_forklift_sensors)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(
    test_control_odometry_adapter
    test/test_control_odometry_adapter.cpp
  )
  target_link_libraries(
    test_control_odometry_adapter
    ${PROJECT_NAME}_core
  )

  ament_add_gtest(
    test_control_odometry_lifecycle_config
    test/test_control_odometry_lifecycle_config.cpp
  )
  target_link_libraries(
    test_control_odometry_lifecycle_config
    ${PROJECT_NAME}_lifecycle
  )
  target_compile_definitions(test_control_odometry_lifecycle_config PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml"
    TJY_MISSION_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/mission.yaml")

  ament_add_gtest(
    test_keepout_mask_core
    test/test_keepout_mask_core.cpp
  )
  target_link_libraries(
    test_keepout_mask_core
    ${PROJECT_NAME}_core
  )

  ament_add_gtest(
    test_keepout_mask_lifecycle
    test/test_keepout_mask_lifecycle.cpp
  )
  target_link_libraries(
    test_keepout_mask_lifecycle
    ${PROJECT_NAME}_lifecycle
  )
  target_compile_definitions(test_keepout_mask_lifecycle PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml"
    TJY_MISSION_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/mission.yaml")

  ament_add_gtest(
    test_navigation_readiness
    test/test_navigation_readiness.cpp
  )
  target_link_libraries(
    test_navigation_readiness
    ${PROJECT_NAME}_core
  )

  ament_add_gtest(
    test_navigation_readiness_ros
    test/test_navigation_readiness_ros.cpp
  )
  target_link_libraries(
    test_navigation_readiness_ros
    ${PROJECT_NAME}_lifecycle
  )
  target_compile_definitions(test_navigation_readiness_ros PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml"
    TJY_MISSION_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/mission.yaml")

  ament_add_gtest(
    test_navigation_runtime_evidence
    test/test_navigation_runtime_evidence.cpp
  )
  target_link_libraries(
    test_navigation_runtime_evidence
    ${PROJECT_NAME}_core
  )

  ament_add_gtest(
    test_twist_intent_adapter
    test/test_twist_intent_adapter.cpp
  )
  target_link_libraries(
    test_twist_intent_adapter
    ${PROJECT_NAME}_core
  )

  ament_add_gtest(
    test_twist_intent_lifecycle_config
    test/test_twist_intent_lifecycle_config.cpp
  )
  target_link_libraries(
    test_twist_intent_lifecycle_config
    ${PROJECT_NAME}_lifecycle
  )
  target_compile_definitions(test_twist_intent_lifecycle_config PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml"
    TJY_MISSION_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/mission.yaml"
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml")

  ament_add_gtest(test_hold_aware_progress_checker
    test/test_hold_aware_progress_checker.cpp)
  target_link_libraries(test_hold_aware_progress_checker
    tjy_forklift_hold_aware_progress_checker)

  ament_add_pytest_test(test_nav2_runtime_assets
    test/test_nav2_runtime_assets.py
    ENV
      TJY_WORKSPACE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}/../..
      TJY_NAVIGATION_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR})

  ament_add_pytest_test(test_navigation_intent_executable
    test/test_navigation_intent_executable.py
    ENV TJY_NAVIGATION_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR})
endif()

ament_package()
