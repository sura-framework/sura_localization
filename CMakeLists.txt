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
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

foreach(target imu_ned_to_enu enu_to_ned_odometry pressure_to_pose rtk_gate)
  add_executable(${target} src/${target}.cpp)
  ament_target_dependencies(${target}
    geometry_msgs
    nav_msgs
    rclcpp
    sensor_msgs
  )
  target_compile_features(${target} PUBLIC cxx_std_17)
endforeach()

ament_target_dependencies(enu_to_ned_odometry
  tf2
  tf2_geometry_msgs
  tf2_ros
)

install(TARGETS
  imu_ned_to_enu
  enu_to_ned_odometry
  pressure_to_pose
  rtk_gate
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
