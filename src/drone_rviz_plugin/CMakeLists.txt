cmake_minimum_required(VERSION 3.0.2)
project(drone_rviz_plugin)

set(CMAKE_CXX_STANDARD 17)

# 查找所需的 ROS 包
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  rviz
  std_msgs
  geometry_msgs
  mavros_msgs
  sensor_msgs
  pluginlib
)

# 查找 Qt5 包
find_package(Qt5 REQUIRED COMPONENTS Core Widgets)
set(QT_LIBRARIES Qt5::Core Qt5::Widgets)

# 配置 catkin 包
catkin_package(
  INCLUDE_DIRS src
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS roscpp rospy rviz std_msgs geometry_msgs mavros_msgs sensor_msgs
)

# 确保包含目录路径
include_directories(
  ${catkin_INCLUDE_DIRS}
)

# 自动处理 Qt MOC、UIC 等
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

# 设置源文件和头文件
set(SOURCES
  src/panels/drone_control_panel.cpp
)

set(HEADERS
  src/panels/drone_control_panel.h
)

# 创建库
add_library(${PROJECT_NAME} ${SOURCES} ${HEADERS})

# 链接 Qt 和 Catkin 库
target_link_libraries(${PROJECT_NAME} ${QT_LIBRARIES} ${catkin_LIBRARIES})

# 安装配置
install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(FILES plugin_description.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(DIRECTORY icons/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/icons
)

