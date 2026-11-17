cmake_minimum_required(VERSION 3.8)
project(tjy_forklift_mission)

find_package(ament_cmake REQUIRED)
find_package(tjy_forklift_config REQUIRED)
find_package(tjy_forklift_interfaces REQUIRED)
find_package(tjy_forklift_hardware REQUIRED)
find_package(yaml-cpp REQUIRED)

# 这里只保留简单任务执行器需要的固定循环定义和原子快照。
# 旧权限协调器、action dispatcher、lifecycle Mission监督器已删除。
add_library(${PROJECT_NAME}_core src/mission_cycle.cpp src/mission_runtime_config.cpp)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_core tjy_forklift_config::tjy_forklift_config_runtime)
ament_target_dependencies(${PROJECT_NAME}_core tjy_forklift_interfaces)

add_library(${PROJECT_NAME}_persistence src/mission_snapshot_store.cpp)
target_compile_features(${PROJECT_NAME}_persistence PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_persistence PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_persistence PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_persistence PUBLIC ${PROJECT_NAME}_core yaml-cpp)

add_executable(forklift_mission_initialize src/mission_initialize_main.cpp)
target_compile_features(forklift_mission_initialize PUBLIC cxx_std_17)
target_compile_options(forklift_mission_initialize PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(forklift_mission_initialize
  ${PROJECT_NAME}_core ${PROJECT_NAME}_persistence
  tjy_forklift_hardware::tjy_forklift_hardware_ownership
  tjy_forklift_config::tjy_forklift_config_runtime)

install(TARGETS ${PROJECT_NAME}_core ${PROJECT_NAME}_persistence
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS forklift_mission_initialize DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(tjy_forklift_config tjy_forklift_interfaces yaml-cpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mission_cycle test/test_mission_cycle.cpp)
  target_link_libraries(test_mission_cycle ${PROJECT_NAME}_core)
  ament_add_gtest(test_mission_snapshot_store test/test_mission_snapshot_store.cpp)
  target_link_libraries(test_mission_snapshot_store ${PROJECT_NAME}_persistence)
  ament_add_gtest(test_mission_runtime_config test/test_mission_runtime_config.cpp)
  target_link_libraries(test_mission_runtime_config ${PROJECT_NAME}_core)
  target_compile_definitions(test_mission_runtime_config PRIVATE
    TJY_MISSION_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/mission.yaml"
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml")
endif()

ament_package()
