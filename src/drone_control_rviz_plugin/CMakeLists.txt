cmake_minimum_required(VERSION 3.0.2)
project(drone_control_rviz_plugin)

## 找到catkin和组件包
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  geometry_msgs
  nav_msgs
  mavros_msgs
  sensor_msgs          # 添加sensor_msgs
  cv_bridge           # 添加cv_bridge
  image_transport     # 添加image_transport
  rviz
  pluginlib
  quadrotor_msgs
)

## 查找OpenCV
find_package(OpenCV REQUIRED)

## 配置Qt5
set(CMAKE_AUTOMOC ON)
find_package(Qt5 REQUIRED COMPONENTS Core Widgets)

## catkin配置
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS
    roscpp
    rospy
    std_msgs
    geometry_msgs
    nav_msgs
    mavros_msgs
    sensor_msgs        # 添加sensor_msgs
    cv_bridge         # 添加cv_bridge
    image_transport   # 添加image_transport
    rviz
    pluginlib
    quadrotor_msgs
  DEPENDS OpenCV      # 添加OpenCV依赖
)

## 包含目录
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}    # 添加OpenCV包含目录
)

## Qt MOC处理
qt5_wrap_cpp(MOC_FILES
  include/${PROJECT_NAME}/drone_control_panel.h
)

## 编译库
add_library(${PROJECT_NAME}
  src/drone_control_panel.cpp
  ${MOC_FILES}
)

## 链接库
target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}       # 添加OpenCV库链接
  Qt5::Core
  Qt5::Widgets
)

## 确保消息依赖
add_dependencies(${PROJECT_NAME} 
  ${${PROJECT_NAME}_EXPORTED_TARGETS} 
  ${catkin_EXPORTED_TARGETS}
)

## 安装配置
install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(FILES plugin.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  OPTIONAL
)
