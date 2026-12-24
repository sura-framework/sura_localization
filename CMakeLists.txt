cmake_minimum_required(VERSION 3.8)
project(sura_localization)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# These nodes can share a process. Each one also has its own executable.
add_library(sura_localization_nodes SHARED
  src/enu_to_ned_odometry.cpp
  src/imu_ned_to_enu.cpp
  src/pressure_to_pose.cpp
)
ament_target_dependencies(sura_localization_nodes
  geometry_msgs
  nav_msgs
  rclcpp
  rclcpp_components
  sensor_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)
target_compile_features(sura_localization_nodes PUBLIC cxx_std_17)

rclcpp_components_register_node(sura_localization_nodes
  PLUGIN "sura_localization::EnuToNedOdometry" EXECUTABLE enu_to_ned_odometry)
rclcpp_components_register_node(sura_localization_nodes
  PLUGIN "sura_localization::ImuNedToEnuNode" EXECUTABLE imu_ned_to_enu)
rclcpp_components_register_node(sura_localization_nodes
  PLUGIN "sura_localization::PressureToPose" EXECUTABLE pressure_to_pose)

add_executable(rtk_gate src/rtk_gate.cpp)
ament_target_dependencies(rtk_gate
  geometry_msgs
  nav_msgs
  rclcpp
  sensor_msgs
)
target_compile_features(rtk_gate PUBLIC cxx_std_17)

install(TARGETS sura_localization_nodes
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS rtk_gate
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
