#ifndef DRONE_CONTROL_PANEL_H
#define DRONE_CONTROL_PANEL_H

#include <QWidget>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QPushButton>
#include <QLabel>
#include <QLineEdit>
#include <QProgressBar>
#include <QGroupBox>
#include <QTimer>

#include <rviz/panel.h>
#include <ros/ros.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandTOL.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <sensor_msgs/BatteryState.h>
#include <geometry_msgs/PoseStamped.h>

namespace drone_rviz_plugin
{

class DroneControlPanel : public rviz::Panel
{
Q_OBJECT

public:
    DroneControlPanel(QWidget* parent = 0);
    virtual ~DroneControlPanel();

    virtual void load(const rviz::Config& config);
    virtual void save(rviz::Config config) const;

private Q_SLOTS:
    void on_arm_button_clicked();
    void on_disarm_button_clicked();
    void on_takeoff_button_clicked();
    void on_land_button_clicked();
    void on_offboard_button_clicked();
    void on_mission_button_clicked();
    void update_status();

private:
    void setup_ui();
    void setup_ros();
    
    // ROS相关
    ros::NodeHandle nh_;
    ros::ServiceClient arming_client_;
    ros::ServiceClient takeoff_client_;
    ros::ServiceClient land_client_;
    ros::ServiceClient set_mode_client_;
    ros::Subscriber state_sub_;
    ros::Subscriber battery_sub_;
    ros::Subscriber pose_sub_;
    
    // 状态回调
    void state_callback(const mavros_msgs::State::ConstPtr& msg);
    void battery_callback(const sensor_msgs::BatteryState::ConstPtr& msg);
    void pose_callback(const geometry_msgs::PoseStamped::ConstPtr& msg);
    
    // UI组件
    QPushButton* arm_button_;
    QPushButton* disarm_button_;
    QPushButton* takeoff_button_;
    QPushButton* land_button_;
    QPushButton* offboard_button_;
    QPushButton* mission_button_;
    
    QLabel* connection_status_;
    QLabel* flight_mode_;
    QLabel* armed_status_;
    QProgressBar* battery_bar_;
    QLabel* altitude_label_;
    QLabel* position_label_;
    
    QLineEdit* takeoff_altitude_;
    
    QTimer* update_timer_;
    
    // 状态变量
    mavros_msgs::State current_state_;
    sensor_msgs::BatteryState battery_state_;
    geometry_msgs::PoseStamped current_pose_;
};

} // namespace drone_rviz_plugin

#endif
