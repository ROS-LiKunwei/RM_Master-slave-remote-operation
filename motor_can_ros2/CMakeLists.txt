cmake_minimum_required(VERSION 3.5)
project(motor_can_ros2)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(pinocchio REQUIRED)

add_library(gravity_compensation STATIC
  src/gravity_compensation.cpp
  src/gravity_compensation_controller.cpp)
target_compile_features(gravity_compensation PUBLIC cxx_std_17)
target_link_libraries(gravity_compensation pinocchio::pinocchio)
ament_target_dependencies(gravity_compensation rclcpp rcl_interfaces)
target_include_directories(gravity_compensation PUBLIC src)

add_executable(motor_can_node src/motor_can_node.cpp src/motor_diagnostics.cpp)
target_link_libraries(motor_can_node gravity_compensation)
ament_target_dependencies(motor_can_node rclcpp diagnostic_msgs sensor_msgs std_msgs std_srvs)

install(TARGETS motor_can_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config scripts DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motor_load_monitor test/test_motor_load_monitor.cpp)
  target_include_directories(test_motor_load_monitor PRIVATE src)
  target_compile_features(test_motor_load_monitor PRIVATE cxx_std_17)
  ament_add_gtest(test_gravity_compensation test/test_gravity_compensation.cpp)
  target_link_libraries(test_gravity_compensation gravity_compensation)
endif()

ament_package()

