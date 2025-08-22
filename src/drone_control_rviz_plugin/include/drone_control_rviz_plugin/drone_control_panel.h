// =================== 头文件修改 drone_control_panel.h ===================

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
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <quadrotor_msgs/TakeoffLand.h>
#include <std_msgs/Bool.h>

// OpenCV includes
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>

namespace drone_control_rviz_plugin
{

class DroneControlPanel : public rviz::Panel
{
    Q_OBJECT

public:
    DroneControlPanel(QWidget* parent = 0);
    virtual ~DroneControlPanel();

    // 拦截状态机枚举
    enum InterceptMode {
        MANUAL_CTRL = 0,
        AUTO_HOVER = 1,
        INTERCEPT_APPROACH = 2,
        INTERCEPT_HOLD = 3,
        AUTO_TAKEOFF = 4,
        AUTO_LAND = 5,
        EMERGENCY = 6,
        VISUAL_TRACKING = 7
    };

    // 重载rviz面板的保存和加载函数
    virtual void load(const rviz::Config& config) override;
    virtual void save(rviz::Config config) const override;

public Q_SLOTS:
    // 按钮回调函数
    void onTakeoffClicked();
    void onLandClicked();
    void onStartInterceptClicked();
    void onStopInterceptClicked();
    void onEmergencyStopClicked();
    void onArmClicked();
    void onDisarmClicked();
    void onHoverModeClicked();
    void onStartVisualTrackingClicked();
    void onStopVisualTrackingClicked();
    
    // 参数改变回调
    void onTakeoffHeightChanged(double height);
    void onInterceptDistanceChanged(double distance);
    void onInterceptSpeedChanged(double speed);
    void onVisualTrackingEnabledChanged(bool enabled);
    
    // 定时器回调
    void updateStatus();
    void updateInterceptFSM();
    void publishControlCommand();

private:
    // 初始化函数
    void initializeUI();
    void initializeROS();
    void setupConnections();
    
    // 状态机处理函数
    void handleManualCtrlState();
    void handleAutoHoverState();
    void handleInterceptApproachState();
    void handleInterceptHoldState();
    void handleAutoTakeoffState();
    void handleAutoLandState();
    void handleEmergencyState();
    void handleVisualTrackingState();
    
    // 拦截算法函数
    void calculateInterceptTrajectory();
    void maintainInterceptPosition();
    double calculateDistanceToTarget();
    
    // OFFBOARD控制辅助函数
    bool ensure_offboard_and_armed_uav0();
    void send_position_target_uav0(double x, double y, double z, double yaw_rad);
    void send_velocity_target_uav0(double vx, double vy, double vz, double yaw_rad);
    
    // 视觉处理函数
    void processVisualDetection(const geometry_msgs::Pose& visual_pose);
    void updateVisualTrackingTarget();
    
    // 辅助函数
    void updateButtonStates();
    void updateModeDisplay();
    void setStatusColor(QLabel* label, const QString& color);
    void logMessage(const QString& message);

    // ROS回调函数
    void uav0StateCallback(const mavros_msgs::State::ConstPtr& msg);
    void uav0OdomCallback(const nav_msgs::Odometry::ConstPtr& msg);
    void uav0PoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
    void uav1PoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
    void uav1StateCallback(const mavros_msgs::State::ConstPtr& msg);
    
    // 视觉回调函数
    void visualMeasureCallback(const geometry_msgs::Pose::ConstPtr& msg);
    void visualKalmanCallback(const geometry_msgs::Pose::ConstPtr& msg);
    void visualPixelCallback(const geometry_msgs::Pose::ConstPtr& msg);

private:
    // ROS相关
    ros::NodeHandle nh_;
    
    // UAV0订阅者
    ros::Subscriber uav0_state_sub_;
    ros::Subscriber uav0_odom_sub_;
    ros::Subscriber uav0_pose_sub_;
    
    // UAV1订阅者（目标）
    ros::Subscriber uav1_pose_sub_;
    ros::Subscriber uav1_state_sub_;
    
    // 视觉订阅者
    ros::Subscriber visual_measure_sub_;
    ros::Subscriber visual_kalman_sub_;
    ros::Subscriber visual_pixel_sub_;
    
    // UAV0服务客户端
    ros::ServiceClient uav0_arming_client_;
    ros::ServiceClient uav0_set_mode_client_;
    ros::ServiceClient uav0_takeoff_client_;
    ros::ServiceClient uav0_land_client_;
    
    // UAV0发布者
    ros::Publisher uav0_local_pos_pub_;
    ros::Publisher uav0_velocity_pub_;
    ros::Publisher uav0_raw_sp_pub_;
    
    // PX4Ctrl发布者（可选）
    ros::Publisher takeoff_land_pub_;
    ros::Publisher fly_trigger_pub_;
    ros::Publisher emergency_stop_pub_;
    
    // 定时器
    QTimer* status_timer_;
    QTimer* fsm_timer_;
    QTimer* control_timer_;
    
    // UI组件
    QVBoxLayout* main_layout_;
    
    // 拦截状态组
    QGroupBox* intercept_status_group_;
    QLabel* intercept_mode_label_;
    QLabel* target_uav1_status_label_;
    QLabel* intercept_distance_label_;
    QLabel* visual_status_label_;
    
    // 飞行控制组
    QGroupBox* flight_control_group_;
    QPushButton* takeoff_button_;
    QPushButton* land_button_;
    QPushButton* start_intercept_button_;
    QPushButton* stop_intercept_button_;
    QPushButton* emergency_stop_button_;
    QPushButton* arm_button_;
    QPushButton* disarm_button_;
    QPushButton* hover_mode_button_;
    QPushButton* start_visual_tracking_button_;
    QPushButton* stop_visual_tracking_button_;
    
    // 参数设置组
    QGroupBox* intercept_params_group_;
    QDoubleSpinBox* takeoff_height_spinbox_;
    QDoubleSpinBox* intercept_distance_spinbox_;
    QDoubleSpinBox* intercept_speed_spinbox_;
    QCheckBox* visual_tracking_enabled_checkbox_;
    
    // 视觉信息组
    QGroupBox* visual_info_group_;
    QLabel* visual_position_label_;
    QLabel* visual_pixel_label_;
    QLabel* visual_depth_label_;
    
    // 状态显示组
    QGroupBox* status_group_;
    QLabel* connection_status_label_;
    QLabel* flight_mode_label_;
    QLabel* armed_status_label_;
    QLabel* altitude_label_;
    QLabel* position_label_;
    QLabel* target_position_label_;
    
    // 日志组
    QGroupBox* log_group_;
    QTextEdit* log_text_;
    
    // 状态变量
    bool is_connected_;
    bool is_armed_;
    bool is_flying_;
    bool is_intercepting_;
    bool target_detected_;
    bool hover_position_set_;
    bool visual_target_detected_;
    bool visual_tracking_enabled_;
    
    double current_altitude_;
    double target_height_;
    double battery_voltage_;
    double takeoff_height_;
    double intercept_distance_;
    double intercept_speed_;
    
    int target_lost_count_;
    int visual_lost_count_;
    
    QString current_flight_mode_;
    
    // 状态机相关
    InterceptMode intercept_mode_;
    
    // UAV状态数据
    mavros_msgs::State uav0_current_state_;
    mavros_msgs::State uav1_current_state_;
    nav_msgs::Odometry uav0_current_odom_;
    geometry_msgs::PoseStamped uav0_current_pose_;
    geometry_msgs::PoseStamped uav1_current_pose_;
    geometry_msgs::PoseStamped desired_pose_;
    geometry_msgs::PoseStamped hover_target_;
    
    // 自动起飞相关
    bool uav0_auto_takeoff_active_;
    geometry_msgs::PoseStamped uav0_takeoff_target_;
    ros::Time uav0_takeoff_start_time_;
    
    // 视觉相关数据
    geometry_msgs::Pose visual_measure_pose_;
    geometry_msgs::Pose visual_kalman_pose_;
    geometry_msgs::Pose visual_pixel_pose_;
    geometry_msgs::PoseStamped visual_target_pose_;
    ros::Time visual_last_detection_time_;
    
    // 目标运动估计
    geometry_msgs::Vector3 uav1_velocity_;
    ros::Time uav1_last_pose_time_;
};

} // namespace drone_control_rviz_plugin

#endif // DRONE_CONTROL_PANEL_H