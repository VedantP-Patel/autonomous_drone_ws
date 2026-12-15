cmake_minimum_required(VERSION 3.20)
project(autopilot_bridge_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(angles REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(px4_msgs QUIET)

add_executable(ardupilot_mavros_bridge src/ardupilot_mavros_bridge.cpp)
target_link_libraries(ardupilot_mavros_bridge PUBLIC
  rclcpp::rclcpp
  diagnostic_updater::diagnostic_updater
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${mavros_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
  tf2_geometry_msgs::tf2_geometry_msgs
  Eigen3::Eigen
)

install(TARGETS ardupilot_mavros_bridge
  DESTINATION lib/${PROJECT_NAME}
)

if(px4_msgs_FOUND)
  message(STATUS "px4_msgs found: building px4_offboard_bridge")
  add_executable(px4_offboard_bridge src/px4_offboard_bridge.cpp)
  target_link_libraries(px4_offboard_bridge PUBLIC
    rclcpp::rclcpp
    diagnostic_updater::diagnostic_updater
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${drone_interfaces_TARGETS}
    ${px4_msgs_TARGETS}
    tf2_geometry_msgs::tf2_geometry_msgs
    angles::angles
    Eigen3::Eigen
  )
  install(TARGETS px4_offboard_bridge
    DESTINATION lib/${PROJECT_NAME}
  )
else()
  message(STATUS "px4_msgs not found: skipping px4_offboard_bridge build (run scripts/install_px4_msgs.sh when deploying PX4)")
endif()

install(DIRECTORY config scripts
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
