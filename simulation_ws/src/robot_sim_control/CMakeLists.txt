cmake_minimum_required(VERSION 3.16)
project(robot_sim_control)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp REQUIRED)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
add_executable(control_guard src/control_guard.cpp)
target_compile_features(control_guard PRIVATE cxx_std_17)
target_compile_options(control_guard PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(control_guard PRIVATE include)
ament_target_dependencies(control_guard geometry_msgs rosgraph_msgs rclcpp sensor_msgs)
install(TARGETS control_guard DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(guard_test test/guard_test.cpp)
  target_include_directories(guard_test PRIVATE include)
  target_compile_features(guard_test PRIVATE cxx_std_17)
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(guard_unit COMMAND "$<TARGET_FILE:guard_test>" TIMEOUT 15
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
endif()

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
ament_package()
