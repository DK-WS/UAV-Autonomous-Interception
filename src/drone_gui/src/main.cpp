#include "mainwindow.h"
#include <QApplication>
#include <ros/ros.h>
#include <QMessageBox>

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);
    
    // 初始化ROS节点
    ros::init(argc, argv, "drone_gui_node");
    
    if (!ros::master::check()) {
        QMessageBox::critical(nullptr, "错误", "无法连接到ROS Master！请确保roscore已启动。");
        return -1;
    }
    
    MainWindow window;
    window.show();
    
    return app.exec();
}