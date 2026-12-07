cmake_minimum_required(VERSION 3.5)
project(mrs_gazebo_common_resources)

# set the correct standards
set(CMAKE_C_STANDARD 99)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 1 == use rclcpp::Timer implementation
# 0 == use MRS's thread timer implementation
set(USE_ROS_TIMER 0)

if(${USE_ROS_TIMER})
  MESSAGE(WARNING "[mrs_gazebo_common_resources]: Compiling with ROS Timers. This can cause high CPU load in runtime.")
endif()

# set the compile options to show code warnings
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

if(ENABLE_COVERAGE)
  message(WARNING "building for coverage, the performance might be limited")

  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} --coverage -fprofile-arcs")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} --coverage -fprofile-arcs")

  add_definitions("-O1")
  add_definitions("-g")
endif()

set(DEPENDENCIES
  ament_cmake
  rclcpp
  gz_sim_vendor
  gz_plugin_vendor
  ros_gz_sim
  std_msgs
  geometry_msgs
  tf2
  tf2_msgs
  tf2_ros
  Eigen3
)

foreach(DEP IN LISTS DEPENDENCIES)
  find_package(${DEP} REQUIRED)
endforeach()

# the gz_*_vendor packages provide version-less gz-sim and gz-plugin for the Gazebo release
# paired with the ROS distro (Jazzy: Harmonic, gz-sim8; Lyrical: Jetty, gz-sim10)
find_package(gz-sim REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)

include_directories(
  include
  ${rclcpp_INCLUDE_DIRECTORIES}
  ${ros_gz_INCLUDE_DIRECTORIES}
  ${ros_gz_sim_INCLUDE_DIRECTORIES}
)

## --------------------------------------------------------------
## |                            Build                           |
## --------------------------------------------------------------

add_library(MrsGazeboCommonResources_MulticopterMotorModel SHARED
  src/mrs_multicopter_motor_model.cpp
)

target_link_libraries(MrsGazeboCommonResources_MulticopterMotorModel
  rclcpp::rclcpp
)

target_link_libraries(MrsGazeboCommonResources_MulticopterMotorModel
  gz-sim::gz-sim
  gz-plugin::register
)

## --------------------------------------------------------------
## |                           Install                          |
## --------------------------------------------------------------

install(TARGETS ${LIBRARIES}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY models
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY worlds
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include
  DESTINATION include/${PROJECT_NAME}
)

ament_export_include_directories(
  include
)

ament_export_libraries(
  MrsGazeboCommonResources_MulticopterMotorModel
)

install(
  TARGETS MrsGazeboCommonResources_MulticopterMotorModel
  LIBRARY DESTINATION lib
)

ament_export_dependencies(
  ${DEPENDENCIES}
)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/extend_gz_sim_resource_path.dsv.in")
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/extend_gz_sim_system_plugin_path.dsv.in")

ament_package()
