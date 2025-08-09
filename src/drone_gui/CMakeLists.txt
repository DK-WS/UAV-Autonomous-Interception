cmake_minimum_required(VERSION 3.0.2)
project(drone_gui)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  mavros_msgs
)

find_package(Qt5 REQUIRED COMPONENTS Core Widgets)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

catkin_package(
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs nav_msgs sensor_msgs mavros_msgs
)

include_directories(${catkin_INCLUDE_DIRS})

# 主程序
add_executable(${PROJECT_NAME}_node
  src/main.cpp
  src/mainwindow.cpp
)

set_target_properties(${PROJECT_NAME}_node PROPERTIES OUTPUT_NAME node PREFIX "")

target_link_libraries(${PROJECT_NAME}_node
  ${catkin_LIBRARIES}
  Qt5::Core
  Qt5::Widgets
)

# 简单测试程序
add_executable(simple_test
  src/simple_test.cpp
)

target_link_libraries(simple_test
  ${catkin_LIBRARIES}
)

install(TARGETS ${PROJECT_NAME}_node simple_test
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
