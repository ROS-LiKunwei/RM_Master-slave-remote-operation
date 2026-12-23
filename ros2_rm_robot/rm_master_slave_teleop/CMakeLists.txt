cmake_minimum_required(VERSION 3.8)
project(rm_master_slave_teleop)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(moveit_core REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rm_ros_interfaces REQUIRED)
find_package(rm_ruckig_otg REQUIRED)
find_package(rm_contact_admittance REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(srdfdom REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(teleop_core src/teleop_core.cpp)
target_compile_features(teleop_core PUBLIC cxx_std_17)
target_include_directories(teleop_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(teleop_core sensor_msgs trajectory_msgs)

add_executable(rm_teleop_bridge src/rm_teleop_bridge.cpp src/contact_force_limit.cpp)
target_compile_features(rm_teleop_bridge PUBLIC cxx_std_17)
target_link_libraries(rm_teleop_bridge teleop_core rm_ruckig_otg::rm_ruckig_otg
  rm_contact_admittance::rm_contact_admittance)
ament_target_dependencies(rm_teleop_bridge
  control_msgs diagnostic_msgs geometry_msgs moveit_core rclcpp rclcpp_action rm_ros_interfaces sensor_msgs
  srdfdom std_msgs std_srvs trajectory_msgs urdf)

add_executable(rm_rviz_joint_master src/rm_rviz_joint_master.cpp)
target_compile_features(rm_rviz_joint_master PUBLIC cxx_std_17)
ament_target_dependencies(rm_rviz_joint_master
  interactive_markers moveit_core rclcpp sensor_msgs srdfdom std_srvs urdf
  visualization_msgs)

add_executable(plan_cartesian_validation src/plan_cartesian_validation.cpp)
target_compile_features(plan_cartesian_validation PUBLIC cxx_std_17)
ament_target_dependencies(plan_cartesian_validation moveit_core srdfdom urdf)

install(TARGETS teleop_core rm_teleop_bridge rm_rviz_joint_master plan_cartesian_validation
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/record_tracking.py scripts/plot_tracking.py scripts/run_validation_trajectory.py
  scripts/report_canfd_timing.py
  scripts/report_udp_speed.py
  scripts/plot_contact_force_bag.py
  scripts/rm_single_joint_master.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_teleop_core test/test_teleop_core.cpp)
  target_link_libraries(test_teleop_core teleop_core)
  ament_add_gtest(test_contact_force_limit test/test_contact_force_limit.cpp src/contact_force_limit.cpp)
  target_link_libraries(test_contact_force_limit teleop_core rm_contact_admittance::rm_contact_admittance)
  ament_target_dependencies(test_contact_force_limit moveit_core)
endif()

ament_export_include_directories(include)
ament_export_libraries(teleop_core)
ament_package()
