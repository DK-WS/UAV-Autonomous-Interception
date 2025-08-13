#ifndef DRONE_CONTROL_PANEL_H
#define DRONE_CONTROL_PANEL_H

#include <rviz/panel.h>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QProgressBar>
#include <QTimer>
#include <QTabWidget>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QSpinBox>
#include <QTextEdit>
#include <QScrollBar>
#include <QDateTime>
#include <QMessageBox>

#include <ros/ros.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandTOL.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/EstimatorStatus.h>
#include <sensor_msgs/BatteryState.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_srvs/Empty.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>

namespace drone_rviz_plugin
{

enum EscapeType {
    SNAKE_PATTERN = 0,
    SPIRAL_PATTERN = 1
};
// 在 drone_control_panel.h 文件中，找到类定义部分，按照以下方式修改：

class DroneControlPanel : public rviz::Panel
{
    Q_OBJECT

public:
    DroneControlPanel(QWidget* parent = nullptr);
    ~DroneControlPanel();

    // RViz Panel 接口
    void load(const rviz::Config& config) override;
    void save(rviz::Config config) const override;

private:
    std::string uav1_namespace_;  // 无人机命名空间，如 "uav1"
    // ===== 轨迹相关常量（删除重复的定义，只保留这一份）=====
    static constexpr double TRAJECTORY_UPDATE_INTERVAL = 0.2;  // 200ms更新间隔
    static constexpr double TRAJECTORY_DISTANCE_THRESHOLD = 0.1; // 10cm距离阈值
    static constexpr size_t MAX_TRAJECTORY_POINTS = 500;  // 最大轨迹点数
    static constexpr double TRAJECTORY_PUBLISH_INTERVAL = 0.5;  // RViz发布间隔500ms

    // ===== UI 组件 =====
    // 状态显示
    QLabel* connection_status_;
    QLabel* flight_mode_;
    QLabel* armed_status_;
    QLabel* ekf_status_label_;
    QLabel* pose_timestamp_label_;
    QProgressBar* battery_bar_;
    QLabel* altitude_label_;
    QLabel* position_label_;

    // 基础控制
    QPushButton* arm_button_;
    QPushButton* disarm_button_;
    QPushButton* takeoff_button_;
    QPushButton* land_button_;
    QPushButton* offboard_button_;
    QPushButton* mission_button_;
    QPushButton* reset_world_button_;
    QPushButton* reset_ekf_button_;
    QPushButton* clear_trajectory_button_;  // 清空轨迹按钮
    QLineEdit* takeoff_altitude_;

    // 翻页控件
    QTabWidget* tab_widget_;

    // 飞行规格控制
    QLineEdit* spec_cruise_xy_speed_;
    QLineEdit* spec_cruise_z_speed_;
    QLineEdit* spec_yaw_rate_;
    QLineEdit* spec_pos_tolerance_;
    QLineEdit* spec_timeout_s_;

    // 目标位置控制
    QLineEdit* goal_x_;
    QLineEdit* goal_y_;
    QLineEdit* goal_z_;
    QLineEdit* goal_yaw_deg_;
    QPushButton* goto_button_;
    QPushButton* stop_goto_button_;

    // 自动起飞控制
    QDoubleSpinBox* auto_takeoff_height_;
    QPushButton* auto_takeoff_button_;

    // 逃逸功能控件
    QComboBox* escape_type_combo_;
    QDoubleSpinBox* escape_amplitude_;
    QDoubleSpinBox* escape_frequency_;
    QDoubleSpinBox* escape_speed_;
    QDoubleSpinBox* escape_climb_rate_;
    QSpinBox* escape_duration_;
    QPushButton* escape_button_;
    QPushButton* stop_escape_button_;

    // 日志终端
    QTextEdit* log_terminal_;
    QPushButton* clear_log_button_;

    // ===== ROS 组件 =====
    ros::NodeHandle nh_;

    // 服务客户端
    ros::ServiceClient arming_client_;
    ros::ServiceClient takeoff_client_;
    ros::ServiceClient land_client_;
    ros::ServiceClient set_mode_client_;
    ros::ServiceClient reset_world_client_;

    // 订阅者
    ros::Subscriber state_sub_;
    ros::Subscriber battery_sub_;
    ros::Subscriber pose_sub_;
    ros::Subscriber ekf_status_sub_;

    // 发布者
    ros::Publisher raw_sp_pub_;
    ros::Publisher trajectory_pub_;
    ros::Publisher trajectory_marker_pub_;

    // ===== 状态变量 =====
    mavros_msgs::State current_state_;
    sensor_msgs::BatteryState battery_state_;
    geometry_msgs::PoseStamped current_pose_;
    geometry_msgs::PoseStamped target_pose_;
    mavros_msgs::EstimatorStatus ekf_status_;

    // 控制状态
    bool goto_active_ = false;
    bool hold_active_ = false;
    bool auto_takeoff_active_ = false;
    bool escape_active_ = false;
    bool waiting_for_ekf_ = false;

    // 时间戳
    ros::Time goto_start_time_;
    ros::Time reset_time_;
    ros::Time escape_start_time_;
    ros::Time last_trajectory_update_;
    ros::Time last_trajectory_publish_;  // 新增：RViz发布时间戳

    // 逃逸相关
    enum EscapeType {
        SNAKE_PATTERN = 0,
        SPIRAL_PATTERN = 1
    };
    EscapeType current_escape_type_;
    geometry_msgs::PoseStamped escape_start_pose_;
    double escape_progress_;

    // 轨迹相关变量
    std::vector<geometry_msgs::Point> trajectory_points_;
    nav_msgs::Path trajectory_path_;
    bool trajectory_dirty_ = false;  // 新增：标记轨迹是否需要重新发布

    // 定时器
    QTimer* update_timer_;
    QTimer* setpoint_timer_;
    QTimer* notification_timer_;

    // 通知标志
    bool pending_goto_complete_ = false;
    bool pending_takeoff_complete_ = false;
    bool pending_escape_complete_ = false;

    // 常量定义
    static constexpr double EKF_WAIT_TIME = 10.0;
    static constexpr double min_takeoff_alt_ = 0.5;
    static constexpr double ascend_vz_cap_ = 2.0;

    // ===== 私有方法 =====
    void setup_ui();
    void setup_ros();

    // ROS 回调
    void state_callback(const mavros_msgs::State::ConstPtr& msg);
    void battery_callback(const sensor_msgs::BatteryState::ConstPtr& msg);
    void pose_callback(const geometry_msgs::PoseStamped::ConstPtr& msg);
    void ekf_status_callback(const mavros_msgs::EstimatorStatus::ConstPtr& msg);

    // 飞行控制辅助函数
    bool check_preflight_conditions();
    bool check_ekf_ready();
    bool check_ekf_ready_silent();
    bool ensure_offboard_and_armed();
    double get_current_yaw_rad() const;
    double get_target_yaw_rad() const;
    void send_position_target(double x, double y, double z, double yaw_rad);
    void send_velocity_target(double vx, double vy, double vz, double yaw_rad);

    // 轨迹相关函数
    void update_trajectory();
    void update_trajectory_path();  // 新增：分离的路径更新函数
    void publish_trajectory();
    void publish_trajectory_markers();
    void publish_trajectory_to_rviz();  // 新增：降频RViz发布函数
    void publish_start_end_markers();  // 新增：起点终点标记函数
    

    // 逃逸轨迹计算
    void update_escape_trajectory();
    void calculate_snake_trajectory(double progress, double& x, double& y, double& z, double& yaw);
    void calculate_spiral_trajectory(double progress, double& x, double& y, double& z, double& yaw);

    // 日志系统
    void log_message(const QString& level, const QString& message);
    void log_info(const QString& message);
    void log_warning(const QString& message);
    void log_error(const QString& message);
    void log_success(const QString& message);

    // 度弧度转换
    double deg2rad(double deg) const { return deg * M_PI / 180.0; }
    double rad2deg(double rad) const { return rad * 180.0 / M_PI; }

private slots:
    // 定时器槽函数
    void clear_trajectory();
    void update_status();
    void publish_setpoint_tick();
    void handle_pending_notifications();

    // 基础控制槽函数
    void on_arm_button_clicked();
    void on_disarm_button_clicked();
    void on_takeoff_button_clicked();
    void on_land_button_clicked();
    void on_offboard_button_clicked();
    void on_mission_button_clicked();
    void on_reset_world_button_clicked();
    void on_reset_ekf_button_clicked();

    // 导航控制槽函数
    void on_goto_button_clicked();
    void on_stop_goto_button_clicked();

    // 逃逸功能槽函数
    void on_auto_takeoff_button_clicked();
    void on_escape_button_clicked();
    void on_stop_escape_button_clicked();
    void on_escape_type_changed();

    // 轨迹和日志槽函数
    void clear_log();
};
} // namespace drone_rviz_plugin

#endif // DRONE_CONTROL_PANEL_H