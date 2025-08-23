#ifndef DRONE_CONTROL_PANEL_H
#define DRONE_CONTROL_PANEL_H

#include <rviz/panel.h>
#include <ros/ros.h>

// Qt includes
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QPushButton>
#include <QLabel>
#include <QDoubleSpinBox>
#include <QComboBox>
#include <QTextEdit>
#include <QTimer>
#include <QProgressBar>
#include <QCheckBox>

// ROS message includes
#include <mavros_msgs/State.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandTOL.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/PositionTarget.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <geometry_msgs/Vector3.h>
#include <geometry_msgs/Pose.h>
#include <sensor_msgs/BatteryState.h>
#include <quadrotor_msgs/TakeoffLand.h>
#include <std_msgs/Bool.h>

namespace drone_control_rviz_plugin
{

class DroneControlPanel : public rviz::Panel
{
    Q_OBJECT

public:
    DroneControlPanel(QWidget* parent = 0);
    virtual ~DroneControlPanel();

    // 简化的状态机枚举
    enum InterceptMode {
        MANUAL_CTRL = 0,        // 手动控制
        HOVER_MODE = 1,         // 悬停模式
        INTERCEPT_MODE = 2,     // 拦截模式
        POSITION_MODE = 3,      // 定点模式
        LANDING_MODE = 4,       // 降落模式
        EMERGENCY = 5           // 紧急停止
    };

    virtual void load(const rviz::Config& config) override;
    virtual void save(rviz::Config config) const override;

public Q_SLOTS:
    // 简化的按钮回调函数
    void onTakeoffClicked();
    void onLandClicked();
    void onHoverModeClicked();
    void onInterceptModeClicked();
    void onPositionModeClicked();
    void onEmergencyStopClicked();
    void onArmClicked();
    void onDisarmClicked();
    
    // 参数改变回调
    void onTakeoffHeightChanged(double height);
    void onHoverPositionXChanged(double x);
    void onHoverPositionYChanged(double y);
    void onHoverYawChanged(double yaw);
    
    // 新增控制参数回调
    void onKpXyChanged(double kp);
    void onKpZChanged(double kp);
    void onKpYawChanged(double kp);
    void onTargetDistanceChanged(double distance);
    void onMaxVelocityChanged(double velocity);
    void onPositionVelocityChanged(double velocity);
    void onPixelDeadZoneChanged(double zone);
    
    // 定时器回调
    void updateStatus();
    void updateFSM();
    void publishControlCommand();

private:
    // 初始化函数
    void initializeUI();
    void initializeROS();
    void setupConnections();
    
    // 简化的状态机处理函数
    void handleManualMode();
    void handleHoverMode();
    void handleInterceptMode();
    void handlePositionMode();
    void handleLandingMode();
    void handleEmergencyMode();
    
    // 控制函数
    bool ensureOffboardAndArmed();
    void sendPositionTarget(double x, double y, double z, double yaw);
    void sendVelocityTarget(double vx, double vy, double vz, double yaw_rate);
    void calculateVisualInterceptVelocity();
    
    // 辅助函数
    void updateButtonStates();
    void updateModeDisplay();
    void setStatusColor(QLabel* label, const QString& color);
    void logMessage(const QString& message);

    // ROS回调函数
    void uav0StateCallback(const mavros_msgs::State::ConstPtr& msg);
    void uav0OdomCallback(const nav_msgs::Odometry::ConstPtr& msg);
    void uav0PoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
    void visualKalmanCallback(const geometry_msgs::Pose::ConstPtr& msg);

private:
    // ROS相关
    ros::NodeHandle nh_;
    
    // 订阅者
    ros::Subscriber uav0_state_sub_;
    ros::Subscriber uav0_odom_sub_;
    ros::Subscriber uav0_pose_sub_;
    ros::Subscriber visual_kalman_sub_;
    
    // 发布者
    ros::Publisher uav0_velocity_pub_;
    
    // 服务客户端
    ros::ServiceClient uav0_arming_client_;
    ros::ServiceClient uav0_set_mode_client_;
    ros::ServiceClient uav0_land_client_;
    
    // 定时器
    QTimer* status_timer_;
    QTimer* fsm_timer_;
    QTimer* control_timer_;
    
    // UI组件
    QVBoxLayout* main_layout_;
    
    // 系统状态组
    QGroupBox* status_group_;
    QLabel* connection_status_label_;
    QLabel* flight_mode_label_;
    QLabel* armed_status_label_;
    QLabel* altitude_label_;
    QLabel* position_label_;
    QLabel* mode_status_label_;
    
    // 视觉信息组
    QGroupBox* visual_info_group_;
    QLabel* visual_status_label_;
    QLabel* visual_position_label_;
    QLabel* visual_pixel_label_;
    QLabel* visual_depth_label_;
    QLabel* control_method_label_;  // 新增：显示当前控制方法
    
    // 控制组
    QGroupBox* control_group_;
    QPushButton* takeoff_button_;
    QPushButton* land_button_;
    QPushButton* hover_mode_button_;
    QPushButton* intercept_mode_button_;
    QPushButton* position_mode_button_;
    QPushButton* emergency_stop_button_;
    QPushButton* arm_button_;
    QPushButton* disarm_button_;
    
    // 参数设置组
    QGroupBox* params_group_;
    QDoubleSpinBox* takeoff_height_spinbox_;
    QDoubleSpinBox* hover_x_spinbox_;
    QDoubleSpinBox* hover_y_spinbox_;
    QDoubleSpinBox* hover_yaw_spinbox_;
    
    // 新增：拦截控制参数组
    QGroupBox* intercept_params_group_;
    QDoubleSpinBox* kp_xy_spinbox_;           // 横向比例系数
    QDoubleSpinBox* kp_z_spinbox_;            // 深度比例系数
    QDoubleSpinBox* kp_yaw_spinbox_;          // 偏航比例系数
    QDoubleSpinBox* target_distance_spinbox_; // 期望跟踪距离
    QDoubleSpinBox* max_velocity_spinbox_;    // 最大速度限制
    QDoubleSpinBox* position_velocity_spinbox_; // 位置控制时的速度
    QDoubleSpinBox* pixel_dead_zone_spinbox_;   // 像素死区
    
    // 日志组
    QGroupBox* log_group_;
    QTextEdit* log_text_;
    
    // 状态变量
    InterceptMode intercept_mode_;
    mavros_msgs::State uav0_current_state_;
    nav_msgs::Odometry uav0_current_odom_;
    geometry_msgs::PoseStamped uav0_current_pose_;
    geometry_msgs::Pose visual_kalman_pose_;
    ros::Time visual_last_detection_time_;
    
    // 控制参数
    bool is_connected_;
    bool is_armed_;
    bool is_flying_;
    bool hover_target_set_;
    bool visual_target_detected_;
    double takeoff_height_;
    geometry_msgs::Point target_hover_position_;
    double target_hover_yaw_;
    QString current_flight_mode_;
    double current_altitude_;
    int debug_counter_;
    
    // 新增：拦截控制参数变量
    double kp_xy_;
    double kp_z_;
    double kp_yaw_;
    double target_distance_;
    double max_velocity_;
    double position_velocity_;
    double pixel_dead_zone_;
};

} // namespace drone_control_rviz_plugin

#endif // DRONE_CONTROL_PANEL_H