cmake_minimum_required(VERSION 3.16)
project(antdroid_bringup VERSION 0.2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(antdroid_edge REQUIRED)
find_package(antdroid_interfaces REQUIRED)
find_package(antdroid_locomotion REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(teleop_intent_shim SHARED
  src/teleop_intent_shim.cpp
)
target_include_directories(teleop_intent_shim
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(teleop_intent_shim
  PUBLIC
    antdroid_locomotion::antdroid_locomotion
)
ament_target_dependencies(teleop_intent_shim
  PUBLIC
    antdroid_interfaces
    geometry_msgs
    rclcpp
    sensor_msgs
)

add_executable(teleop_intent_shim_node src/teleop_intent_shim_node.cpp)
target_link_libraries(teleop_intent_shim_node teleop_intent_shim)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY launch config systemd
  DESTINATION share/${PROJECT_NAME}
)

install(
  TARGETS teleop_intent_shim_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS teleop_intent_shim
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_teleop_intent_shim test/test_teleop_intent_shim.cpp)
  target_link_libraries(test_teleop_intent_shim teleop_intent_shim antdroid_edge::antdroid_edge)

  ament_add_gtest(test_h2_edge_conformance test/test_h2_edge_conformance.cpp)
  target_link_libraries(test_h2_edge_conformance teleop_intent_shim antdroid_edge::antdroid_edge)
endif()

ament_export_include_directories(include)
ament_export_libraries(teleop_intent_shim)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  antdroid_interfaces
  antdroid_locomotion
  geometry_msgs
  rclcpp
  sensor_msgs
)

ament_package()
