# CMakeLists.txt 关键部分
cmake_minimum_required(VERSION 3.0.2)
project(drone_control_rviz_plugin)

find_package(catkin REQUIRED COMPONENTS
  rviz
  roscpp
  rospy
  std_msgs
  geometry_msgs
  mavros_msgs
  nav_msgs
  sensor_msgs
  quadrotor_msgs
)

find_package(Qt5 REQUIRED COMPONENTS Core Widgets)
set(CMAKE_AUTOMOC ON)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS rviz roscpp rospy std_msgs geometry_msgs mavros_msgs nav_msgs sensor_msgs quadrotor_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${Qt5Core_INCLUDE_DIRS}
  ${Qt5Widgets_INCLUDE_DIRS}
)

set(HEADER_FILES
  include/drone_control_rviz_plugin/drone_control_panel.h
)

set(SOURCE_FILES
  src/drone_control_panel.cpp
)

add_library(${PROJECT_NAME} ${SOURCE_FILES} ${HEADER_FILES})

target_link_libraries(${PROJECT_NAME} 
  ${catkin_LIBRARIES} 
  ${Qt5Core_LIBRARIES}
  ${Qt5Widgets_LIBRARIES}
)