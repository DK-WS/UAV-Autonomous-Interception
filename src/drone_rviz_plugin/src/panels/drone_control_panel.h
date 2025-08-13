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
#include <QMessageBox>
#include <QTabWidget>
#include <QComboBox>
#include <QSpinBox>
#include <QDoubleSpinBox>
#include <QTextEdit>
#include <QScrollBar>
#include <QDateTime>

#include <rviz/panel.h>
#include <rviz/config.h>

#include <ros/ros.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandTOL.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/EstimatorStatus.h>
#include <sensor_msgs/BatteryState.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_srvs/Empty.h>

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
    void on_reset_world_button_clicked();

    // 新增：EKF重置和等待
    void on_reset_ekf_button_clicked();

    // 新增：逃逸功能
    void on_auto_takeoff_button_clicked();
    void on_escape_button_clicked();
    void on_stop_escape_button_clicked();
    void on_escape_type_changed();

    // 延迟通知处理
    void handle_pending_notifications();

    // 日志终端处理
    void clear_log();

private:
    void setup_ui();
    void setup_ros();

    // ROS
    ros::NodeHandle nh_;
    ros::ServiceClient arming_client_;
    ros::ServiceClient takeoff_client_;
    ros::ServiceClient land_client_;
    ros::ServiceClient set_mode_client_;
    ros::ServiceClient reset_world_client_;
    
    ros::Subscriber state_sub_;
    ros::Subscriber battery_sub_;
    ros::Subscriber pose_sub_;
    ros::Subscriber ekf_status_sub_;  // 新增：EKF状态订阅

    // PositionTarget 发布器（PX4 内部控制器）
    ros::Publisher raw_sp_pub_;

    // 回调
    void state_callback(const mavros_msgs::State::ConstPtr& msg);
    void battery_callback(const sensor_msgs::BatteryState::ConstPtr& msg);
    void pose_callback(const geometry_msgs::PoseStamped::ConstPtr& msg);
    void ekf_status_callback(const mavros_msgs::EstimatorStatus::ConstPtr& msg);  // 新增

    // UI 组件
    QPushButton* arm_button_;
    QPushButton* disarm_button_;
    QPushButton* takeoff_button_;
    QPushButton* land_button_;
    QPushButton* offboard_button_;
    QPushButton* mission_button_;
    QPushButton* reset_world_button_;
    QPushButton* reset_ekf_button_;  // 新增：EKF重置按钮

    QLabel* connection_status_;
    QLabel* flight_mode_;
    QLabel* armed_status_;
    QLabel* ekf_status_label_;       // 新增：EKF状态显示
    QLabel* pose_timestamp_label_;   // 新增：位置数据时间戳
    QProgressBar* battery_bar_;
    QLabel* altitude_label_;
    QLabel* position_label_;

    QLineEdit* takeoff_altitude_;

    // 翻页功能
    QTabWidget* tab_widget_;

    // 终端日志窗口
    QTextEdit* log_terminal_;
    QPushButton* clear_log_button_;

    // 第一页：飞行规格 + 飞往固定点
    QLineEdit* spec_cruise_xy_speed_;   // m/s
    QLineEdit* spec_cruise_z_speed_;    // m/s
    QLineEdit* spec_yaw_rate_;          // deg/s（信息展示）
    QLineEdit* spec_pos_tolerance_;     // m
    QLineEdit* spec_timeout_s_;         // s

    QLineEdit* goal_x_;
    QLineEdit* goal_y_;
    QLineEdit* goal_z_;
    QLineEdit* goal_yaw_deg_;
    QPushButton* goto_button_;
    QPushButton* stop_goto_button_;

    // 第二页：逃逸功能
    QDoubleSpinBox* auto_takeoff_height_;   // 自动起飞高度
    QPushButton* auto_takeoff_button_;      // 自动起飞按钮
    QPushButton* escape_button_;            // 一键逃逸按钮
    QPushButton* stop_escape_button_;       // 停止逃逸按钮
    
    QComboBox* escape_type_combo_;          // 逃逸轨迹类型选择
    QDoubleSpinBox* escape_amplitude_;      // 轨迹振幅
    QDoubleSpinBox* escape_frequency_;      // 轨迹频率
    QDoubleSpinBox* escape_speed_;          // 逃逸速度
    QDoubleSpinBox* escape_climb_rate_;     // 爬升速率
    QSpinBox* escape_duration_;             // 逃逸持续时间(秒)

    // 定时器
    QTimer* update_timer_;    // 状态刷新（10Hz）
    QTimer* setpoint_timer_;  // 指令发布（20Hz）

    // 状态变量
    mavros_msgs::State current_state_;
    sensor_msgs::BatteryState battery_state_;
    geometry_msgs::PoseStamped current_pose_;
    mavros_msgs::EstimatorStatus ekf_status_;  // 新增：EKF状态

    // 导航状态
    bool goto_active_ = false;      // 正在导航到目标
    bool hold_active_ = false;      // 到达后保持悬停（持续发送 setpoint）
    ros::Time goto_start_time_;
    geometry_msgs::PoseStamped target_pose_; // 仅保存目标（ENU）

    // 逃逸功能状态
    enum EscapeType {
        SNAKE_PATTERN,   // 蛇形轨迹
        SPIRAL_PATTERN   // 螺旋轨迹
    };
    
    bool auto_takeoff_active_ = false;    // 自动起飞状态
    bool escape_active_ = false;          // 逃逸状态
    ros::Time escape_start_time_;         // 逃逸开始时间
    geometry_msgs::PoseStamped escape_start_pose_;  // 逃逸起始位置
    EscapeType current_escape_type_;      // 当前逃逸类型
    double escape_progress_;              // 逃逸进度参数(0-1)

    // 状态通知（避免阻塞弹窗）
    bool pending_goto_complete_ = false;
    bool pending_takeoff_complete_ = false;
    bool pending_escape_complete_ = false;
    QTimer* notification_timer_;          // 延迟通知定时器

    // 起飞辅助（速度上升）
    double min_takeoff_alt_ = 1.0;  // 若当前高度低于此值，优先用 vz>0 拉升
    double ascend_vz_cap_   = 1.5;  // 安全上限（m/s）

    // 新增：复位后等待状态
    bool waiting_for_ekf_ = false;
    ros::Time reset_time_;
    const double EKF_WAIT_TIME = 5.0;  // 复位后等待EKF收敛的时间(秒)

    // 帮助方法
    bool ensure_offboard_and_armed();
    bool check_preflight_conditions();     // 新增：预检查
    bool check_ekf_ready();                // 新增：EKF就绪检查
    bool check_ekf_ready_silent();         // 新增：静默EKF检查
    void reset_ekf_origin();               // 新增：重置EKF原点
    double get_current_yaw_rad() const;    // 新增：获取当前偏航角
    inline double deg2rad(double d) const { return d * M_PI / 180.0; }
    double get_target_yaw_rad() const;

    // 日志系统
    void log_message(const QString& level, const QString& message);
    void log_info(const QString& message);
    void log_warning(const QString& message);
    void log_error(const QString& message);
    void log_success(const QString& message);

    // 逃逸轨迹计算
    void calculate_snake_trajectory(double progress, double& x, double& y, double& z, double& yaw);
    void calculate_spiral_trajectory(double progress, double& x, double& y, double& z, double& yaw);
    void update_escape_trajectory();       // 更新逃逸轨迹

    // 发送 PositionTarget（两种形态）
    void send_position_target(double x, double y, double z, double yaw_rad);
    void send_velocity_target(double vx, double vy, double vz, double yaw_rad);
};

} // namespace drone_rviz_plugin

#endif // DRONE_CONTROL_PANEL_H