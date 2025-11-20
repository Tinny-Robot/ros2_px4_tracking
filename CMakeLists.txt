cmake_minimum_required(VERSION 3.16)
project(ros2_px4_tracking)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(mavros REQUIRED)
# find_package(yolo_ros REQUIRED) # yolo_ros is a python package
find_package(apriltag REQUIRED)
find_package(apriltag_msgs REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Eigen3 REQUIRED)

# Include directories
include_directories(
  include
  ${Eigen3_INCLUDE_DIRS}
)

# Interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/PIDGains.srv"
  DEPENDENCIES std_msgs
)

# Library
add_library(kf_tracker_lib
  src/kf_tracker.cpp
)
target_include_directories(kf_tracker_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${Eigen3_INCLUDE_DIRS}
)
ament_target_dependencies(kf_tracker_lib
  rclcpp
  geometry_msgs
  std_msgs
  mavros_msgs
)
rosidl_target_interfaces(kf_tracker_lib
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

# Node
add_executable(kf_tracker_node
  src/kf_tracker_node.cpp
)
target_include_directories(kf_tracker_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${Eigen3_INCLUDE_DIRS}
)
ament_target_dependencies(kf_tracker_node
  rclcpp
  geometry_msgs
  std_msgs
  mavros_msgs
)
target_link_libraries(kf_tracker_node kf_tracker_lib)

### Python node installation ###
install(
  PROGRAMS
  scripts/apriltag_setpoint_publisher.py
  scripts/mavros_offboard_controller.py
  scripts/start_tracking.sh
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS kf_tracker_lib kf_tracker_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY launch config models worlds media rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
