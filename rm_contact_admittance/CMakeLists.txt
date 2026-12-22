cmake_minimum_required(VERSION 3.8)
project(rm_contact_admittance)

find_package(ament_cmake REQUIRED)

add_library(rm_contact_admittance STATIC src/controller.cpp)
target_compile_features(rm_contact_admittance PUBLIC cxx_std_17)
target_compile_options(rm_contact_admittance PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(rm_contact_admittance PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
install(TARGETS rm_contact_admittance EXPORT export_rm_contact_admittance ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

set(MUJOCO_ROOT "" CACHE PATH "Optional MuJoCo installation or pip package directory")
if(MUJOCO_ROOT)
  find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h PATHS "${MUJOCO_ROOT}/include" NO_DEFAULT_PATH REQUIRED)
  find_library(MUJOCO_LIBRARY NAMES mujoco libmujoco.so.3.8.0
    PATHS "${MUJOCO_ROOT}" "${MUJOCO_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)
  find_package(Eigen3 REQUIRED)
  find_package(tinyxml2_vendor REQUIRED)
  find_package(TinyXML2 REQUIRED)
  find_package(glfw3 REQUIRED)
  foreach(dependency rclcpp diagnostic_msgs geometry_msgs sensor_msgs std_msgs std_srvs trajectory_msgs rm_ros_interfaces)
    find_package(${dependency} REQUIRED)
  endforeach()
  add_executable(rml63_mujoco_contact_sim src/mujoco_contact_sim.cpp)
  target_compile_features(rml63_mujoco_contact_sim PRIVATE cxx_std_17)
  target_compile_options(rml63_mujoco_contact_sim PRIVATE -Wall -Wextra -Wpedantic)
  target_include_directories(rml63_mujoco_contact_sim PRIVATE "${MUJOCO_INCLUDE_DIR}")
  ament_target_dependencies(rml63_mujoco_contact_sim
    rclcpp diagnostic_msgs geometry_msgs sensor_msgs std_msgs std_srvs trajectory_msgs rm_ros_interfaces)
  target_link_libraries(rml63_mujoco_contact_sim
    "${MUJOCO_LIBRARY}" Eigen3::Eigen tinyxml2::tinyxml2 glfw)
  get_filename_component(MUJOCO_LIBRARY_DIR "${MUJOCO_LIBRARY}" DIRECTORY)
  set_target_properties(rml63_mujoco_contact_sim PROPERTIES INSTALL_RPATH "${MUJOCO_LIBRARY_DIR}")
  install(TARGETS rml63_mujoco_contact_sim DESTINATION lib/${PROJECT_NAME})
endif()

ament_export_targets(export_rm_contact_admittance HAS_LIBRARY_TARGET)
ament_package()
