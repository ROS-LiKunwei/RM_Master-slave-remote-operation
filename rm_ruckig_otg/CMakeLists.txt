cmake_minimum_required(VERSION 3.8)
project(rm_ruckig_otg)

find_package(ament_cmake REQUIRED)
find_package(ruckig REQUIRED)

add_library(rm_ruckig_otg SHARED src/online_trajectory.cpp src/abg_predictor.cpp)
target_compile_features(rm_ruckig_otg PUBLIC cxx_std_17)
target_include_directories(rm_ruckig_otg PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(rm_ruckig_otg PUBLIC ruckig::ruckig)

install(TARGETS rm_ruckig_otg EXPORT export_rm_ruckig_otg
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rm_ruckig_otg test/test_online_trajectory.cpp)
  target_link_libraries(test_rm_ruckig_otg rm_ruckig_otg)
endif()

ament_export_targets(export_rm_ruckig_otg HAS_LIBRARY_TARGET)
ament_export_dependencies(ruckig)
ament_package()
