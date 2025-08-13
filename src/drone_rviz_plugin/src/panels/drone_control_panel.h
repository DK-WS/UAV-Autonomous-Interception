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
#include <mavros_msgs/PositionTarget.h>
#include <sensor_msgs/BatteryState.h>
#include <geometry_msgs/PoseStamped.h>

#include <cmath>

namespace drone_rviz_plugin
{

class DroneControlPanel : public rviz::Panel
{
    Q_OBJECT  // 确保 Q_OBJECT 宏位于类定义的顶部

public:
    explicit DroneControlPanel(QWidget* parent = 0);
    ~DroneControlPanel() override;

    void load(const rviz::Config& config) override;
    void save(rviz::Config config) const override;

private Q_SLOTS:  // 确保槽函数在 private Q_SLOTS 部分声明
    // 基础控制
    void on_arm_button_clicked();
    void on_disarm_button_clicked();
    void on_takeoff_button_clicked();
    void on_land_button_clicked();
    void on_offboard_button_clicked();
    void on_mission_button_clicked();
    void update_status();

    // Goto 控制（使用 setpoint_raw/local）
    void on_goto_button_clicked();
    void on_stop_goto_button_clicked();
    void publish_setpoint_tick();

    // 仿真复位按钮点击处理
    void on_reset_world_button_clicked();  // 声明槽函数

private:
    QPushButton* reset_world_button_;  // 添加这个成员变量
    void setup_ui();
    void setup_ros();

    // ROS
    ros::ServiceClient reset_world_client_;
    ros::NodeHandle nh_;
    ros::ServiceClient arming_client_;
    ros::ServiceClient takeoff_client_;
    ros::ServiceClient land_client_;
    ros::ServiceClient set_mode_client_;
    ros::Subscriber state_sub_;
    ros::Subscriber battery_sub_;
    ros::Subscriber pose_sub_;

    // PositionTarget 发布器（PX4 内部控制器）
    ros::Publisher raw_sp_pub_;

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

    // 飞行规格
    QLineEdit* spec_cruise_xy_speed_;   // m/s
    QLineEdit* spec_cruise_z_speed_;    // m/s
    QLineEdit* spec_yaw_rate_;          // deg/s（信息展示）
    QLineEdit* spec_pos_tolerance_;     // m
    QLineEdit* spec_timeout_s_;         // s

    // 目标
    QLineEdit* goal_x_;
    QLineEdit* goal_y_;
    QLineEdit* goal_z_;
    QLineEdit* goal_yaw_deg_;
    QPushButton* goto_button_;
    QPushButton* stop_goto_button_;

    // 定时器
    QTimer* update_timer_;    // 状态刷新（10Hz）
    QTimer* setpoint_timer_;  // 指令发布（20Hz）

    // 状态变量
    mavros_msgs::State current_state_;
    sensor_msgs::BatteryState battery_state_;
    geometry_msgs::PoseStamped current_pose_;

    // 导航状态
    bool goto_active_ = false;      // 正在导航到目标
    bool hold_active_ = false;      // 到达后保持悬停（持续发送 setpoint）
    ros::Time goto_start_time_;
    geometry_msgs::PoseStamped target_pose_; // 仅保存目标（ENU）

    // 起飞辅助（速度上升）
    double min_takeoff_alt_ = 1.0;  // 若当前高度低于此值，优先用 vz>0 拉升
    double ascend_vz_cap_   = 1.5;  // 安全上限（m/s）

    // 帮助方法
    bool ensure_offboard_and_armed();
    inline double deg2rad(double d) const { return d * M_PI / 180.0; }
    double get_target_yaw_rad() const;

    // 发送 PositionTarget（两种形态）
    void send_position_target(double x, double y, double z, double yaw_rad);
    void send_velocity_target(double vx, double vy, double vz, double yaw_rad);
};

} // namespace drone_rviz_plugin

#endif // DRONE_CONTROL_PANEL_H
