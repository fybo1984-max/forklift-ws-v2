cmake_minimum_required(VERSION 3.8)
project(tjy_forklift_config)

find_package(ament_cmake REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME}_runtime
  src/runtime_config.cpp
)
target_compile_features(${PROJECT_NAME}_runtime PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME}_runtime PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME}_runtime PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_runtime PUBLIC yaml-cpp)

add_executable(tjy_runtime_config_inspect src/runtime_config_inspect_main.cpp)
target_compile_features(tjy_runtime_config_inspect PRIVATE cxx_std_17)
target_compile_options(tjy_runtime_config_inspect PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(tjy_runtime_config_inspect ${PROJECT_NAME}_runtime)

# The three root YAML files are the only operator-facing tuning surface.
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../config/"
  DESTINATION "share/${PROJECT_NAME}/config")
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../maps/active/"
  DESTINATION "share/${PROJECT_NAME}/maps/active")

install(TARGETS ${PROJECT_NAME}_runtime
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)
install(TARGETS tjy_runtime_config_inspect
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(yaml-cpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_runtime_config test/test_runtime_config.cpp)
  target_link_libraries(test_runtime_config ${PROJECT_NAME}_runtime)
  target_compile_definitions(test_runtime_config PRIVATE
    TJY_VEHICLE_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/vehicle.yaml"
    TJY_MISSION_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../config/mission.yaml")
endif()

ament_package()
