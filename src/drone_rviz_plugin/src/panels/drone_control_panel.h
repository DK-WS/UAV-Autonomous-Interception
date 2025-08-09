#ifndef DRONE_CONTROL_PANEL_H
#define DRONE_CONTROL_PANEL_H

#include <QWidget>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QPushButton>
#include <QLabel>
#include <QLineEdit>
#include <QProgressBar>
#include <QGroupBox>
#include <QTimer>

#include <rviz/panel.h>
#include <rviz/config.h>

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
    explicit DroneControlPanel(QWidget* parent = 0);
    ~DroneControlPanel() override;

    void load(const rviz::Config& config) override;
    void save(rviz::Config config) const override;

private Q_SLOTS:
    // 基础控制
    void on_arm_button_clicked();
    void on_disarm_button_clicked();
    void on_takeoff_button_clicked();
    void on_land_button_clicked();
    void on_offboard_button_clicked();
    void on_mission_button_clicked();
    void update_status();

    // 新增：Goto 功能
    void on_goto_button_clicked();
    void on_stop_goto_button_clicked();
    void publish_setpoint_tick();

private:
    void setup_ui();
    void setup_ros();

    // ROS
    ros::NodeHandle nh_;
    ros::ServiceClient arming_client_;
    ros::ServiceClient takeoff_client_;
    ros::ServiceClient land_client_;
    ros::ServiceClient set_mode_client_;
    ros::Subscriber state_sub_;
    ros::Subscriber battery_sub_;
    ros::Subscriber pose_sub_;
    ros::Publisher  setpoint_pub_;  // 新增：位置 setpoint 发布器

    // 回调
    void state_callback(const mavros_msgs::State::ConstPtr& msg);
    void battery_callback(const sensor_msgs::BatteryState::ConstPtr& msg);
    void pose_callback(const geometry_msgs::PoseStamped::ConstPtr& msg);

    // UI 组件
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

    // 新增：飞行规格
    QLineEdit* spec_cruise_xy_speed_;   // m/s
    QLineEdit* spec_cruise_z_speed_;    // m/s
    QLineEdit* spec_yaw_rate_;          // deg/s（信息展示）
    QLineEdit* spec_pos_tolerance_;     // m
    QLineEdit* spec_timeout_s_;         // s

    // 新增：Goto
    QLineEdit* goal_x_;
    QLineEdit* goal_y_;
    QLineEdit* goal_z_;
    QLineEdit* goal_yaw_deg_;
    QPushButton* goto_button_;
    QPushButton* stop_goto_button_;

    // 定时器
    QTimer* update_timer_;
    QTimer* setpoint_timer_; // 20 Hz setpoint 发布

    // 状态
    mavros_msgs::State current_state_;
    sensor_msgs::BatteryState battery_state_;
    geometry_msgs::PoseStamped current_pose_;

    // Goto 状态
    bool goto_active_ = false;
    ros::Time goto_start_time_;
    geometry_msgs::PoseStamped target_pose_;

    // 帮助方法
    bool ensure_offboard_and_armed();
    void send_pose(const geometry_msgs::PoseStamped& p);
};

} // namespace drone_rviz_plugin

#endif // DRONE_CONTROL_PANEL_H
