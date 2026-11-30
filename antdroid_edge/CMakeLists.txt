cmake_minimum_required(VERSION 3.16)
project(antdroid_edge VERSION 0.2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(antdroid_interfaces REQUIRED)
find_package(antdroid_locomotion REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(controller_interface QUIET)
find_package(hardware_interface QUIET)
find_package(realtime_tools QUIET)

add_library(${PROJECT_NAME} SHARED
  src/pca9685_driver.cpp
  src/antdroid_servo_system.cpp
  src/mpu6050_driver.cpp
  src/madgwick_filter.cpp
  src/balance_reflex.cpp
  src/edge_safety_supervisor.cpp
  src/gait_controller.cpp
)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME}
  PUBLIC
    antdroid_locomotion::antdroid_locomotion
)
ament_target_dependencies(${PROJECT_NAME}
  PUBLIC
    antdroid_interfaces
    rclcpp
    rclcpp_lifecycle
    sensor_msgs
)

add_executable(edge_control_node src/edge_control_node.cpp)
target_link_libraries(edge_control_node ${PROJECT_NAME})

pluginlib_export_plugin_description_file(hardware_interface antdroid_edge_plugins.xml)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(
  PROGRAMS
    scripts/pca9685_bench_tool.py
    scripts/imu_calibration_tool.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS edge_control_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_pca9685_math test/test_pca9685_math.cpp)
  target_link_libraries(test_pca9685_math ${PROJECT_NAME})
  target_compile_definitions(test_pca9685_math PRIVATE
    SERVO_CALIBRATION_YAML_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/servo_calibration.yaml"
  )

  ament_add_gtest(test_servo_system_and_controller test/test_servo_system_and_controller.cpp)
  target_link_libraries(test_servo_system_and_controller ${PROJECT_NAME})

  ament_add_gtest(test_balance_reflex test/test_balance_reflex.cpp)
  target_link_libraries(test_balance_reflex ${PROJECT_NAME})

  ament_add_gtest(test_edge_safety_supervisor test/test_edge_safety_supervisor.cpp)
  target_link_libraries(test_edge_safety_supervisor ${PROJECT_NAME})
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  antdroid_interfaces
  antdroid_locomotion
  pluginlib
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
)

ament_package()
