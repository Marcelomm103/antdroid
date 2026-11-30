cmake_minimum_required(VERSION 3.16)
project(antdroid_locomotion VERSION 0.2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/hexapod_config.cpp
  src/leg_kinematics.cpp
  src/body_posture_solver.cpp
  src/slew_rate_limiter.cpp
  src/gait_generator.cpp
)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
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

  ament_add_gtest(test_hexapod_config test/test_hexapod_config.cpp)
  target_link_libraries(test_hexapod_config ${PROJECT_NAME})
  target_compile_definitions(test_hexapod_config PRIVATE
    HEXAPOD_DEFAULT_GEOMETRY_YAML_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/hexapod_geometry.yaml"
  )

  ament_add_gtest(test_purity_no_ros test/test_purity_no_ros.cpp)
  target_link_libraries(test_purity_no_ros ${PROJECT_NAME})
  target_compile_definitions(test_purity_no_ros PRIVATE
    ANTDROID_LOCOMOTION_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
  )

  ament_add_gtest(test_leg_ik_golden test/test_leg_ik_golden.cpp)
  target_link_libraries(test_leg_ik_golden ${PROJECT_NAME})

  ament_add_gtest(test_body_posture test/test_body_posture.cpp)
  target_link_libraries(test_body_posture ${PROJECT_NAME})

  ament_add_gtest(test_gait_continuity test/test_gait_continuity.cpp)
  target_link_libraries(test_gait_continuity ${PROJECT_NAME})
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

ament_package()
