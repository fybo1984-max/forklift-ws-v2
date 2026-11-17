cmake_minimum_required(VERSION 3.8)
project(tjy_forklift_localization)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(cartographer_ros_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tjy_forklift_interfaces REQUIRED)
find_package(tjy_forklift_config REQUIRED)
find_package(tjy_forklift_sensors REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME}_core
  src/localization_readiness.cpp
  src/localization_quality_gate.cpp
  src/localization_runtime_evidence.cpp
  src/map_bundle.cpp
  src/ros_localization_adapter.cpp
)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_core PUBLIC OpenSSL::Crypto yaml-cpp)
ament_target_dependencies(${PROJECT_NAME}_core PUBLIC diagnostic_msgs geometry_msgs)

add_library(${PROJECT_NAME}_lifecycle
  src/localization_quality_lifecycle_node.cpp
  src/localization_runtime_lifecycle_node.cpp
)
target_compile_features(${PROJECT_NAME}_lifecycle PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_lifecycle PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_lifecycle PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_lifecycle PUBLIC
  cartographer_ros_msgs diagnostic_msgs geometry_msgs lifecycle_msgs rclcpp rclcpp_lifecycle tf2 tf2_ros
  tjy_forklift_interfaces)
target_link_libraries(${PROJECT_NAME}_lifecycle PUBLIC ${PROJECT_NAME}_core)

add_executable(forklift_localization_quality_node
  src/localization_quality_node_main.cpp
)
target_compile_features(forklift_localization_quality_node PUBLIC cxx_std_17)
target_compile_options(forklift_localization_quality_node PRIVATE
  -Wall -Wextra -Wpedantic)
ament_target_dependencies(forklift_localization_quality_node PUBLIC rclcpp)
target_link_libraries(forklift_localization_quality_node
  PUBLIC ${PROJECT_NAME}_lifecycle)

add_executable(forklift_localization_runtime_node
  src/localization_runtime_node_main.cpp
)
target_compile_features(forklift_localization_runtime_node PUBLIC cxx_std_17)
target_compile_options(forklift_localization_runtime_node PRIVATE
  -Wall -Wextra -Wpedantic)
ament_target_dependencies(forklift_localization_runtime_node PUBLIC
  ament_index_cpp rclcpp tjy_forklift_config tjy_forklift_sensors)
target_link_libraries(forklift_localization_runtime_node
  PUBLIC ${PROJECT_NAME}_lifecycle)

install(TARGETS ${PROJECT_NAME}_core ${PROJECT_NAME}_lifecycle
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS forklift_localization_quality_node forklift_localization_runtime_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  cartographer_ros_msgs diagnostic_msgs geometry_msgs lifecycle_msgs OpenSSL rclcpp rclcpp_lifecycle
  tf2 tf2_ros tjy_forklift_interfaces yaml-cpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_map_bundle test/test_map_bundle.cpp)
  target_link_libraries(test_map_bundle ${PROJECT_NAME}_core)
  target_compile_definitions(test_map_bundle PRIVATE
    TJY_WORKSPACE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../.."
    TJY_MISSION_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/mission.yaml")

  ament_add_gtest(test_localization_quality_gate test/test_localization_quality_gate.cpp)
  target_link_libraries(test_localization_quality_gate ${PROJECT_NAME}_core)

  ament_add_gtest(test_ros_localization_adapter test/test_ros_localization_adapter.cpp)
  target_link_libraries(test_ros_localization_adapter ${PROJECT_NAME}_core)

  ament_add_gtest(test_localization_quality_runtime
    test/test_localization_quality_runtime.cpp)
  target_link_libraries(test_localization_quality_runtime
    ${PROJECT_NAME}_lifecycle)

  ament_add_gtest(test_localization_runtime_evidence
    test/test_localization_runtime_evidence.cpp)
  target_link_libraries(test_localization_runtime_evidence
    ${PROJECT_NAME}_core)

  ament_add_gtest(test_localization_readiness
    test/test_localization_readiness.cpp)
  target_link_libraries(test_localization_readiness
    ${PROJECT_NAME}_core)

  ament_add_gtest(test_localization_readiness_ros
    test/test_localization_readiness_ros.cpp)
  target_link_libraries(test_localization_readiness_ros
    ${PROJECT_NAME}_lifecycle)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_cartographer_assets test/test_cartographer_assets.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/launch)
  set_tests_properties(test_cartographer_assets PROPERTIES
    ENVIRONMENT "TJY_LOCALIZATION_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR};TJY_WORKSPACE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}/../..")

  ament_add_pytest_test(test_mapping_assets test/test_mapping_assets.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/launch)
  set_tests_properties(test_mapping_assets PROPERTIES
    ENVIRONMENT "TJY_LOCALIZATION_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR};TJY_WORKSPACE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}/../..")
endif()

ament_package()
