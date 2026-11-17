cmake_minimum_required(VERSION 3.8)
project(tjy_forklift_sensors)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tjy_forklift_config REQUIRED)
find_package(tjy_forklift_interfaces REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME}_config
  src/sensor_config.cpp
)
target_compile_features(${PROJECT_NAME}_config PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_config PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_config PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_config PUBLIC yaml-cpp)

add_library(${PROJECT_NAME}_installed_config
  src/installed_sensor_configuration.cpp
)
target_compile_features(${PROJECT_NAME}_installed_config PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_installed_config PRIVATE
  -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_installed_config PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_installed_config ament_index_cpp)
target_link_libraries(${PROJECT_NAME}_installed_config
  ${PROJECT_NAME}_config
  tjy_forklift_config::tjy_forklift_config_runtime)

add_library(${PROJECT_NAME}_h30_conditioner
  src/h30_imu_conditioner.cpp
)
target_compile_features(${PROJECT_NAME}_h30_conditioner PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_h30_conditioner PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_h30_conditioner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_h30_conditioner sensor_msgs)

add_library(${PROJECT_NAME}_h30_yesense_decoder
  src/h30_yesense_decoder.cpp
)
target_compile_features(${PROJECT_NAME}_h30_yesense_decoder PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_h30_yesense_decoder PRIVATE
  -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_h30_yesense_decoder PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_h30_yesense_decoder
  builtin_interfaces sensor_msgs)

add_library(${PROJECT_NAME}_h30_serial_runtime
  src/h30_serial_runtime.cpp
)
target_compile_features(${PROJECT_NAME}_h30_serial_runtime PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_h30_serial_runtime PRIVATE
  -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_h30_serial_runtime PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_h30_serial_runtime
  builtin_interfaces sensor_msgs)
target_link_libraries(${PROJECT_NAME}_h30_serial_runtime
  ${PROJECT_NAME}_config ${PROJECT_NAME}_h30_yesense_decoder)

add_library(${PROJECT_NAME}_h30_serial_lifecycle
  src/h30_serial_lifecycle_node.cpp
)
target_compile_features(${PROJECT_NAME}_h30_serial_lifecycle PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_h30_serial_lifecycle PRIVATE
  -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_h30_serial_lifecycle PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_h30_serial_lifecycle
  rclcpp rclcpp_lifecycle sensor_msgs tjy_forklift_interfaces)
target_link_libraries(${PROJECT_NAME}_h30_serial_lifecycle
  ${PROJECT_NAME}_config ${PROJECT_NAME}_h30_serial_runtime)

add_library(${PROJECT_NAME}_c32_self_filter
  src/c32_self_filter.cpp
  src/scan_ground_filter.cpp
)
target_compile_features(${PROJECT_NAME}_c32_self_filter PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_c32_self_filter PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_c32_self_filter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_c32_self_filter
  sensor_msgs tf2 tjy_forklift_config tjy_forklift_interfaces)

add_library(${PROJECT_NAME}_static_tf
  src/static_transform_adapter.cpp
)
target_compile_features(${PROJECT_NAME}_static_tf PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_static_tf PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_static_tf PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_static_tf
  builtin_interfaces geometry_msgs tf2 tf2_geometry_msgs)

add_library(${PROJECT_NAME}_olei_v2_decoder
  src/olei_v2_decoder.cpp
)
target_compile_features(${PROJECT_NAME}_olei_v2_decoder PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_olei_v2_decoder PRIVATE
  -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_olei_v2_decoder PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_olei_v2_decoder
  builtin_interfaces sensor_msgs)

add_library(${PROJECT_NAME}_olei_udp_runtime
  src/olei_udp_runtime.cpp
)
target_compile_features(${PROJECT_NAME}_olei_udp_runtime PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_olei_udp_runtime PRIVATE
  -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_olei_udp_runtime PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_olei_udp_runtime
  builtin_interfaces sensor_msgs)
target_link_libraries(${PROJECT_NAME}_olei_udp_runtime
  ${PROJECT_NAME}_olei_v2_decoder)

add_library(${PROJECT_NAME}_olei_udp_lifecycle
  src/olei_udp_lifecycle_node.cpp
)
target_compile_features(${PROJECT_NAME}_olei_udp_lifecycle PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_olei_udp_lifecycle PRIVATE
  -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_olei_udp_lifecycle PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_olei_udp_lifecycle
  rclcpp rclcpp_lifecycle sensor_msgs tjy_forklift_interfaces)
target_link_libraries(${PROJECT_NAME}_olei_udp_lifecycle
  ${PROJECT_NAME}_config ${PROJECT_NAME}_olei_udp_runtime)

add_library(${PROJECT_NAME}_d435i_precision_observation
  src/d435i_precision_observation_adapter.cpp
)
target_compile_features(${PROJECT_NAME}_d435i_precision_observation PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_d435i_precision_observation PRIVATE
  -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_d435i_precision_observation PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_d435i_precision_observation
  builtin_interfaces geometry_msgs tjy_forklift_interfaces)

add_library(${PROJECT_NAME}_d435i_pallet_detector
  src/d435i_pallet_detector.cpp
  src/npy_xyzrgb_reader.cpp
)

add_library(${PROJECT_NAME}_pointcloud2_xyzrgb
  src/pointcloud2_xyzrgb.cpp
)
target_compile_features(${PROJECT_NAME}_pointcloud2_xyzrgb PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_pointcloud2_xyzrgb PRIVATE
  -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_pointcloud2_xyzrgb PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_pointcloud2_xyzrgb sensor_msgs)
target_compile_features(${PROJECT_NAME}_d435i_pallet_detector PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_d435i_pallet_detector PRIVATE
  -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_d435i_pallet_detector PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(${PROJECT_NAME}_d435i_tf_adapter
  src/d435i_tf_adapter.cpp
)
target_compile_features(${PROJECT_NAME}_d435i_tf_adapter PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_d435i_tf_adapter PRIVATE
  -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_d435i_tf_adapter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_d435i_tf_adapter geometry_msgs)

add_library(${PROJECT_NAME}_d435i_precision_lifecycle
  src/d435i_precision_observation_lifecycle_node.cpp
)
target_compile_features(${PROJECT_NAME}_d435i_precision_lifecycle PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_d435i_precision_lifecycle PRIVATE
  -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_d435i_precision_lifecycle PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_d435i_precision_lifecycle
  geometry_msgs rclcpp rclcpp_lifecycle tjy_forklift_interfaces)
target_link_libraries(${PROJECT_NAME}_d435i_precision_lifecycle
  ${PROJECT_NAME}_config ${PROJECT_NAME}_d435i_precision_observation)

add_library(${PROJECT_NAME}_d435i_pallet_detector_lifecycle
  src/d435i_pallet_detector_lifecycle_node.cpp
)
target_compile_features(${PROJECT_NAME}_d435i_pallet_detector_lifecycle PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_d435i_pallet_detector_lifecycle PRIVATE
  -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_d435i_pallet_detector_lifecycle PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_d435i_pallet_detector_lifecycle
  builtin_interfaces rclcpp rclcpp_lifecycle sensor_msgs std_msgs
  tf2_ros tjy_forklift_interfaces)
target_link_libraries(${PROJECT_NAME}_d435i_pallet_detector_lifecycle
  ${PROJECT_NAME}_config ${PROJECT_NAME}_d435i_pallet_detector
  ${PROJECT_NAME}_d435i_tf_adapter ${PROJECT_NAME}_pointcloud2_xyzrgb)

add_executable(tjy_sensor_config_inspect src/sensor_config_inspect_main.cpp)
target_compile_features(tjy_sensor_config_inspect PRIVATE cxx_std_17)
target_compile_options(tjy_sensor_config_inspect PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(tjy_sensor_config_inspect ${PROJECT_NAME}_config)

add_executable(tjy_static_tf_publisher src/static_tf_publisher_main.cpp)
target_compile_features(tjy_static_tf_publisher PRIVATE cxx_std_17)
target_compile_options(tjy_static_tf_publisher PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(tjy_static_tf_publisher
  rclcpp tf2_ros)
target_link_libraries(tjy_static_tf_publisher
  ${PROJECT_NAME}_installed_config ${PROJECT_NAME}_static_tf
  tjy_forklift_config::tjy_forklift_config_runtime)

add_executable(tjy_h30_imu_conditioner src/h30_imu_conditioner_main.cpp)
target_compile_features(tjy_h30_imu_conditioner PRIVATE cxx_std_17)
target_compile_options(tjy_h30_imu_conditioner PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(tjy_h30_imu_conditioner
  rclcpp sensor_msgs)
target_link_libraries(tjy_h30_imu_conditioner
  ${PROJECT_NAME}_installed_config ${PROJECT_NAME}_h30_conditioner)

add_executable(forklift_h30_serial_node src/h30_serial_node_main.cpp)
target_compile_features(forklift_h30_serial_node PRIVATE cxx_std_17)
target_compile_options(forklift_h30_serial_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(forklift_h30_serial_node
  rclcpp rclcpp_lifecycle)
target_link_libraries(forklift_h30_serial_node
  ${PROJECT_NAME}_installed_config ${PROJECT_NAME}_h30_serial_lifecycle)

add_executable(tjy_c32_self_filter src/c32_self_filter_main.cpp)
target_compile_features(tjy_c32_self_filter PRIVATE cxx_std_17)
target_compile_options(tjy_c32_self_filter PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(tjy_c32_self_filter
  rclcpp sensor_msgs tjy_forklift_config tjy_forklift_interfaces)
target_link_libraries(tjy_c32_self_filter
  ${PROJECT_NAME}_c32_self_filter ${PROJECT_NAME}_installed_config
  tjy_forklift_config::tjy_forklift_config_runtime)

add_executable(
  forklift_d435i_precision_observation_node
  src/d435i_precision_observation_node_main.cpp)
target_compile_features(forklift_d435i_precision_observation_node PRIVATE cxx_std_17)
target_compile_options(forklift_d435i_precision_observation_node PRIVATE
  -Wall -Wextra -Wpedantic)
ament_target_dependencies(forklift_d435i_precision_observation_node
  rclcpp rclcpp_lifecycle)
target_link_libraries(forklift_d435i_precision_observation_node
  ${PROJECT_NAME}_d435i_precision_lifecycle ${PROJECT_NAME}_installed_config)

add_executable(tjy_d435i_pallet_replay src/d435i_pallet_replay_main.cpp)
target_compile_features(tjy_d435i_pallet_replay PRIVATE cxx_std_17)
target_compile_options(tjy_d435i_pallet_replay PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(tjy_d435i_pallet_replay
  ${PROJECT_NAME}_config ${PROJECT_NAME}_d435i_pallet_detector
  ${PROJECT_NAME}_d435i_tf_adapter)

add_executable(
  forklift_d435i_pallet_detector_node
  src/d435i_pallet_detector_node_main.cpp)
target_compile_features(forklift_d435i_pallet_detector_node PRIVATE cxx_std_17)
target_compile_options(forklift_d435i_pallet_detector_node PRIVATE
  -Wall -Wextra -Wpedantic)
ament_target_dependencies(forklift_d435i_pallet_detector_node
  rclcpp rclcpp_lifecycle)
target_link_libraries(forklift_d435i_pallet_detector_node
  ${PROJECT_NAME}_d435i_pallet_detector_lifecycle ${PROJECT_NAME}_installed_config)

add_executable(forklift_olei_udp_node src/olei_udp_node_main.cpp)
target_compile_features(forklift_olei_udp_node PRIVATE cxx_std_17)
target_compile_options(forklift_olei_udp_node PRIVATE
  -Wall -Wextra -Wpedantic)
ament_target_dependencies(forklift_olei_udp_node
  rclcpp rclcpp_lifecycle)
target_link_libraries(forklift_olei_udp_node
  ${PROJECT_NAME}_installed_config ${PROJECT_NAME}_olei_udp_lifecycle)

install(TARGETS
  ${PROJECT_NAME}_config
  ${PROJECT_NAME}_installed_config
  ${PROJECT_NAME}_c32_self_filter
  ${PROJECT_NAME}_h30_conditioner
  ${PROJECT_NAME}_h30_yesense_decoder
  ${PROJECT_NAME}_h30_serial_runtime
  ${PROJECT_NAME}_h30_serial_lifecycle
  ${PROJECT_NAME}_static_tf
  ${PROJECT_NAME}_olei_v2_decoder
  ${PROJECT_NAME}_olei_udp_runtime
  ${PROJECT_NAME}_olei_udp_lifecycle
  ${PROJECT_NAME}_d435i_precision_observation
  ${PROJECT_NAME}_d435i_precision_lifecycle
  ${PROJECT_NAME}_d435i_pallet_detector
  ${PROJECT_NAME}_d435i_tf_adapter
  ${PROJECT_NAME}_pointcloud2_xyzrgb
  ${PROJECT_NAME}_d435i_pallet_detector_lifecycle
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)
install(TARGETS
  tjy_sensor_config_inspect
  tjy_c32_self_filter
  tjy_h30_imu_conditioner
  forklift_h30_serial_node
  tjy_static_tf_publisher
  forklift_d435i_precision_observation_node
  tjy_d435i_pallet_replay
  forklift_d435i_pallet_detector_node
  forklift_olei_udp_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  builtin_interfaces geometry_msgs rclcpp rclcpp_lifecycle sensor_msgs std_msgs tf2
  tf2_geometry_msgs tf2_ros tjy_forklift_config tjy_forklift_interfaces yaml-cpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_sensor_config test/test_sensor_config.cpp)
  target_link_libraries(test_sensor_config ${PROJECT_NAME}_config)
  target_compile_definitions(test_sensor_config PRIVATE
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml")

  ament_add_gtest(
    test_c32_self_filter
    test/test_c32_self_filter.cpp)
  target_link_libraries(test_c32_self_filter
    ${PROJECT_NAME}_c32_self_filter ${PROJECT_NAME}_config
    tjy_forklift_config::tjy_forklift_config_runtime)
  target_compile_definitions(test_c32_self_filter PRIVATE
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml"
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml")

  ament_add_gtest(
    test_h30_imu_conditioner
    test/test_h30_imu_conditioner.cpp)
  target_link_libraries(test_h30_imu_conditioner
    ${PROJECT_NAME}_config ${PROJECT_NAME}_h30_conditioner)
  target_compile_definitions(test_h30_imu_conditioner PRIVATE
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml")

  ament_add_gtest(
    test_h30_yesense_decoder
    test/test_h30_yesense_decoder.cpp)
  target_link_libraries(test_h30_yesense_decoder
    ${PROJECT_NAME}_h30_yesense_decoder)

  ament_add_gtest(
    test_h30_serial_runtime
    test/test_h30_serial_runtime.cpp)
  target_link_libraries(test_h30_serial_runtime
    ${PROJECT_NAME}_config ${PROJECT_NAME}_h30_serial_runtime)
  target_compile_definitions(test_h30_serial_runtime PRIVATE
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml")

  ament_add_gtest(
    test_static_transform_adapter
    test/test_static_transform_adapter.cpp)
  target_link_libraries(test_static_transform_adapter
    ${PROJECT_NAME}_config ${PROJECT_NAME}_static_tf
    tjy_forklift_config::tjy_forklift_config_runtime)
  target_compile_definitions(test_static_transform_adapter PRIVATE
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml"
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml")

  ament_add_gtest(
    test_olei_v2_decoder
    test/test_olei_v2_decoder.cpp)
  target_link_libraries(test_olei_v2_decoder
    ${PROJECT_NAME}_config ${PROJECT_NAME}_olei_v2_decoder)
  target_compile_definitions(test_olei_v2_decoder PRIVATE
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml")

  ament_add_gtest(
    test_olei_udp_runtime
    test/test_olei_udp_runtime.cpp)
  target_link_libraries(test_olei_udp_runtime
    ${PROJECT_NAME}_config ${PROJECT_NAME}_olei_udp_runtime)
  target_compile_definitions(test_olei_udp_runtime PRIVATE
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml")

  ament_add_gtest(
    test_d435i_precision_observation_adapter
    test/test_d435i_precision_observation_adapter.cpp)
  target_link_libraries(test_d435i_precision_observation_adapter
    ${PROJECT_NAME}_config ${PROJECT_NAME}_d435i_precision_observation)
  target_compile_definitions(test_d435i_precision_observation_adapter PRIVATE
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml")

  ament_add_gtest(
    test_d435i_pallet_detector
    test/test_d435i_pallet_detector.cpp)
  target_link_libraries(test_d435i_pallet_detector
    ${PROJECT_NAME}_config ${PROJECT_NAME}_d435i_pallet_detector)
  target_compile_definitions(test_d435i_pallet_detector PRIVATE
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml")

  ament_add_gtest(
    test_d435i_tf_adapter
    test/test_d435i_tf_adapter.cpp)
  target_link_libraries(test_d435i_tf_adapter
    ${PROJECT_NAME}_d435i_tf_adapter)

  ament_add_gtest(
    test_npy_xyzrgb_reader
    test/test_npy_xyzrgb_reader.cpp)
  target_link_libraries(test_npy_xyzrgb_reader
    ${PROJECT_NAME}_d435i_pallet_detector)

  ament_add_gtest(
    test_pointcloud2_xyzrgb
    test/test_pointcloud2_xyzrgb.cpp)
  target_link_libraries(test_pointcloud2_xyzrgb
    ${PROJECT_NAME}_pointcloud2_xyzrgb)

  ament_add_gtest(
    test_d435i_pallet_detector_lifecycle_node
    test/test_d435i_pallet_detector_lifecycle_node.cpp)
  target_link_libraries(test_d435i_pallet_detector_lifecycle_node
    ${PROJECT_NAME}_d435i_pallet_detector_lifecycle)
  ament_target_dependencies(test_d435i_pallet_detector_lifecycle_node
    rclcpp rclcpp_lifecycle)
  target_compile_definitions(test_d435i_pallet_detector_lifecycle_node PRIVATE
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml")

  ament_add_gtest(
    test_d435i_precision_observation_lifecycle_node
    test/test_d435i_precision_observation_lifecycle_node.cpp)
  target_link_libraries(test_d435i_precision_observation_lifecycle_node
    ${PROJECT_NAME}_d435i_precision_lifecycle)
  ament_target_dependencies(test_d435i_precision_observation_lifecycle_node
    rclcpp rclcpp_lifecycle)
  target_compile_definitions(test_d435i_precision_observation_lifecycle_node PRIVATE
    TJY_SENSOR_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/sensors.yaml")

  ament_add_pytest_test(
    test_c32_driver_wrapper
    test/test_c32_driver_wrapper.py)

  ament_add_pytest_test(
    test_d435i_driver_wrapper
    test/test_d435i_driver_wrapper.py)

  ament_add_pytest_test(
    test_d435i_perception_pipeline
    test/test_d435i_perception_pipeline.py)

  ament_add_pytest_test(
    test_c32_scan_pipeline
    test/test_c32_scan_pipeline.py
    ENV
      TJY_WORKSPACE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}/../..
      TJY_SENSORS_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR})
endif()

ament_package()
