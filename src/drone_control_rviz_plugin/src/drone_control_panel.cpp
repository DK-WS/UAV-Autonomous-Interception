
#include "drone_control_rviz_plugin/drone_control_panel.h"
#include <pluginlib/class_list_macros.h>
#include <QTime>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/PositionTarget.h>
#include <quadrotor_msgs/TakeoffLand.h>
#include <std_msgs/Bool.h>

namespace drone_control_rviz_plugin
{

DroneControlPanel::DroneControlPanel(QWidget* parent)
    : rviz::Panel(parent)
    , is_connected_(false)
    , is_armed_(false)
    , is_flying_(false)
    , is_intercepting_(false)
    , target_detected_(false)
    , hover_position_set_(false)
    , visual_target_detected_(false)
    , visual_tracking_enabled_(false)
    , current_altitude_(0.0)
    , target_height_(0.0)
    , battery_voltage_(0.0)
    , takeoff_height_(2.0)
    , intercept_mode_(MANUAL_CTRL)
    , target_lost_count_(0)
    , visual_lost_count_(0)
    , intercept_distance_(2.0)
    , intercept_speed_(3.0)
    , uav0_auto_takeoff_active_(false)
{
    initializeUI();
    initializeROS();
    setupConnections();
    
    // 状态机更新定时器
    fsm_timer_ = new QTimer(this);
    connect(fsm_timer_, &QTimer::timeout, this, &DroneControlPanel::updateInterceptFSM);
    fsm_timer_->start(50); // 20Hz状态机更新
}

DroneControlPanel::~DroneControlPanel()
{
    if (status_timer_)
        status_timer_->stop();
    if (fsm_timer_)
        fsm_timer_->stop();
    if (control_timer_)
        control_timer_->stop();
}

void DroneControlPanel::initializeUI()
{
    main_layout_ = new QVBoxLayout;
    
    // 创建拦截任务状态组
    intercept_status_group_ = new QGroupBox("拦截任务状态");
    QGridLayout* intercept_status_layout = new QGridLayout;
    
    intercept_mode_label_ = new QLabel("模式: 手动控制");
    intercept_mode_label_->setStyleSheet("QLabel { color: blue; font-weight: bold; font-size: 14px; }");
    target_uav1_status_label_ = new QLabel("UAV1状态: 未检测");
    target_uav1_status_label_->setStyleSheet("QLabel { color: gray; font-weight: bold; }");
    intercept_distance_label_ = new QLabel("拦截距离: -- m");
    visual_status_label_ = new QLabel("视觉状态: 未启用");
    visual_status_label_->setStyleSheet("QLabel { color: gray; font-weight: bold; }");
    
    intercept_status_layout->addWidget(intercept_mode_label_, 0, 0, 1, 2);
    intercept_status_layout->addWidget(target_uav1_status_label_, 1, 0);
    intercept_status_layout->addWidget(intercept_distance_label_, 1, 1);
    intercept_status_layout->addWidget(visual_status_label_, 2, 0, 1, 2);
    intercept_status_group_->setLayout(intercept_status_layout);
    
    // 创建飞行控制组
    flight_control_group_ = new QGroupBox("UAV0 飞行控制");
    QGridLayout* flight_layout = new QGridLayout;
    
    takeoff_button_ = new QPushButton("一键起飞");
    land_button_ = new QPushButton("安全着陆");
    start_intercept_button_ = new QPushButton("开始拦截UAV1");
    stop_intercept_button_ = new QPushButton("停止拦截");
    emergency_stop_button_ = new QPushButton("紧急停止");
    arm_button_ = new QPushButton("解锁");
    disarm_button_ = new QPushButton("上锁");
    hover_mode_button_ = new QPushButton("悬停模式");
    start_visual_tracking_button_ = new QPushButton("开始视觉跟踪");
    stop_visual_tracking_button_ = new QPushButton("停止视觉跟踪");
    
    // 设置按钮样式
    takeoff_button_->setStyleSheet("QPushButton { background-color: #4CAF50; color: white; font-weight: bold; padding: 8px; }");
    land_button_->setStyleSheet("QPushButton { background-color: #2196F3; color: white; font-weight: bold; padding: 8px; }");
    emergency_stop_button_->setStyleSheet("QPushButton { background-color: #f44336; color: white; font-weight: bold; padding: 8px; }");
    start_intercept_button_->setStyleSheet("QPushButton { background-color: #FF9800; color: white; font-weight: bold; padding: 8px; }");
    stop_intercept_button_->setStyleSheet("QPushButton { background-color: #9E9E9E; color: white; font-weight: bold; padding: 8px; }");
    hover_mode_button_->setStyleSheet("QPushButton { background-color: #9C27B0; color: white; font-weight: bold; padding: 8px; }");
    start_visual_tracking_button_->setStyleSheet("QPushButton { background-color: #00BCD4; color: white; font-weight: bold; padding: 8px; }");
    stop_visual_tracking_button_->setStyleSheet("QPushButton { background-color: #607D8B; color: white; font-weight: bold; padding: 8px; }");
    
    flight_layout->addWidget(takeoff_button_, 0, 0);
    flight_layout->addWidget(land_button_, 0, 1);
    flight_layout->addWidget(hover_mode_button_, 1, 0);
    flight_layout->addWidget(start_intercept_button_, 1, 1);
    flight_layout->addWidget(start_visual_tracking_button_, 2, 0);
    flight_layout->addWidget(stop_visual_tracking_button_, 2, 1);
    flight_layout->addWidget(stop_intercept_button_, 3, 0);
    flight_layout->addWidget(emergency_stop_button_, 3, 1);
    flight_layout->addWidget(arm_button_, 4, 0);
    flight_layout->addWidget(disarm_button_, 4, 1);
    
    flight_control_group_->setLayout(flight_layout);
    
    // 拦截参数设置组
    intercept_params_group_ = new QGroupBox("拦截参数设置");
    QGridLayout* param_layout = new QGridLayout;
    
    param_layout->addWidget(new QLabel("起飞高度 (m):"), 0, 0);
    takeoff_height_spinbox_ = new QDoubleSpinBox;
    takeoff_height_spinbox_->setRange(0.5, 10.0);
    takeoff_height_spinbox_->setSingleStep(0.1);
    takeoff_height_spinbox_->setValue(2.0);
    takeoff_height_spinbox_->setDecimals(1);
    param_layout->addWidget(takeoff_height_spinbox_, 0, 1);
    
    param_layout->addWidget(new QLabel("拦截距离 (m):"), 1, 0);
    intercept_distance_spinbox_ = new QDoubleSpinBox;
    intercept_distance_spinbox_->setRange(0.5, 10.0);
    intercept_distance_spinbox_->setSingleStep(0.1);
    intercept_distance_spinbox_->setValue(2.0);
    intercept_distance_spinbox_->setDecimals(1);
    param_layout->addWidget(intercept_distance_spinbox_, 1, 1);
    
    param_layout->addWidget(new QLabel("拦截速度 (m/s):"), 2, 0);
    intercept_speed_spinbox_ = new QDoubleSpinBox;
    intercept_speed_spinbox_->setRange(0.5, 8.0);
    intercept_speed_spinbox_->setSingleStep(0.1);
    intercept_speed_spinbox_->setValue(3.0);
    intercept_speed_spinbox_->setDecimals(1);
    param_layout->addWidget(intercept_speed_spinbox_, 2, 1);
    
    param_layout->addWidget(new QLabel("启用视觉跟踪:"), 3, 0);
    visual_tracking_enabled_checkbox_ = new QCheckBox;
    visual_tracking_enabled_checkbox_->setChecked(false);
    param_layout->addWidget(visual_tracking_enabled_checkbox_, 3, 1);
    
    intercept_params_group_->setLayout(param_layout);
    
    // 视觉信息组
    visual_info_group_ = new QGroupBox("视觉检测信息");
    QGridLayout* visual_layout = new QGridLayout;
    
    visual_layout->addWidget(new QLabel("目标位置:"), 0, 0);
    visual_position_label_ = new QLabel("--");
    visual_layout->addWidget(visual_position_label_, 0, 1);
    
    visual_layout->addWidget(new QLabel("像素坐标:"), 1, 0);
    visual_pixel_label_ = new QLabel("--");
    visual_layout->addWidget(visual_pixel_label_, 1, 1);
    
    visual_layout->addWidget(new QLabel("目标深度:"), 2, 0);
    visual_depth_label_ = new QLabel("--");
    visual_layout->addWidget(visual_depth_label_, 2, 1);
    
    visual_info_group_->setLayout(visual_layout);
    
    // 状态显示组
    status_group_ = new QGroupBox("UAV0 系统状态");
    QGridLayout* status_layout = new QGridLayout;
    
    status_layout->addWidget(new QLabel("连接状态:"), 0, 0);
    connection_status_label_ = new QLabel("未连接");
    connection_status_label_->setStyleSheet("QLabel { color: red; font-weight: bold; }");
    status_layout->addWidget(connection_status_label_, 0, 1);
    
    status_layout->addWidget(new QLabel("飞行模式:"), 1, 0);
    flight_mode_label_ = new QLabel("MANUAL");
    status_layout->addWidget(flight_mode_label_, 1, 1);
    
    status_layout->addWidget(new QLabel("解锁状态:"), 2, 0);
    armed_status_label_ = new QLabel("上锁");
    armed_status_label_->setStyleSheet("QLabel { color: red; font-weight: bold; }");
    status_layout->addWidget(armed_status_label_, 2, 1);
    
    status_layout->addWidget(new QLabel("当前高度:"), 3, 0);
    altitude_label_ = new QLabel("0.0 m");
    status_layout->addWidget(altitude_label_, 3, 1);
    
    status_layout->addWidget(new QLabel("当前位置:"), 4, 0);
    position_label_ = new QLabel("(0.0, 0.0, 0.0)");
    status_layout->addWidget(position_label_, 4, 1);
    
    status_layout->addWidget(new QLabel("UAV1位置:"), 5, 0);
    target_position_label_ = new QLabel("--");
    status_layout->addWidget(target_position_label_, 5, 1);
    
    status_group_->setLayout(status_layout);
    
    // 日志显示组
    log_group_ = new QGroupBox("系统日志");
    QVBoxLayout* log_layout = new QVBoxLayout;
    
    log_text_ = new QTextEdit;
    log_text_->setMaximumHeight(150);
    log_text_->setReadOnly(true);
    log_text_->setStyleSheet(
        "QTextEdit { "
        "background-color: #1e1e1e; "
        "color: #ffffff; "
        "font-family: 'Courier New', monospace; "
        "font-size: 10px; "
        "border: 1px solid #444444; "
        "}"
    );
    log_layout->addWidget(log_text_);
    
    log_group_->setLayout(log_layout);
    
    // 添加所有组到主布局
    main_layout_->addWidget(intercept_status_group_);
    main_layout_->addWidget(flight_control_group_);
    main_layout_->addWidget(intercept_params_group_);
    main_layout_->addWidget(visual_info_group_);
    main_layout_->addWidget(status_group_);
    main_layout_->addWidget(log_group_);
    
    setLayout(main_layout_);
    
    updateButtonStates();
}
void DroneControlPanel::initializeROS()
{
    // UAV0相关订阅者
    uav0_state_sub_ = nh_.subscribe("/uav0/mavros/state", 10, 
        &DroneControlPanel::uav0StateCallback, this);
    uav0_odom_sub_ = nh_.subscribe("/uav0/mavros/local_position/odom", 10, 
        &DroneControlPanel::uav0OdomCallback, this);
    uav0_pose_sub_ = nh_.subscribe("/uav0/mavros/local_position/pose", 10, 
        &DroneControlPanel::uav0PoseCallback, this);
    
    // UAV1目标订阅者
    uav1_pose_sub_ = nh_.subscribe("/uav1/mavros/local_position/pose", 10, 
        &DroneControlPanel::uav1PoseCallback, this);
    uav1_state_sub_ = nh_.subscribe("/uav1/mavros/state", 10, 
        &DroneControlPanel::uav1StateCallback, this);
    
    // 视觉系统订阅者
    visual_measure_sub_ = nh_.subscribe("/cv_hsv/Image_center_kalman", 10,
        &DroneControlPanel::visualKalmanCallback, this);
    visual_pixel_sub_ = nh_.subscribe("/cv_hsv/Pixel", 10,
        &DroneControlPanel::visualPixelCallback, this);
    
    // 服务客户端 - UAV0
    uav0_arming_client_ = nh_.serviceClient<mavros_msgs::CommandBool>("/uav0/mavros/cmd/arming");
    uav0_set_mode_client_ = nh_.serviceClient<mavros_msgs::SetMode>("/uav0/mavros/set_mode");
    uav0_takeoff_client_ = nh_.serviceClient<mavros_msgs::CommandTOL>("/uav0/mavros/cmd/takeoff");
    uav0_land_client_ = nh_.serviceClient<mavros_msgs::CommandTOL>("/uav0/mavros/cmd/land");
    
    // 发布者 - UAV0控制
    uav0_local_pos_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/uav0/mavros/setpoint_position/local", 10);
    uav0_velocity_pub_ = nh_.advertise<mavros_msgs::PositionTarget>("/uav0/mavros/setpoint_raw/local", 10);
    uav0_raw_sp_pub_ = nh_.advertise<mavros_msgs::PositionTarget>("/uav0/mavros/setpoint_raw/local", 10);
    
    // PX4Ctrl相关发布者（如果使用PX4Ctrl）
    takeoff_land_pub_ = nh_.advertise<quadrotor_msgs::TakeoffLand>("/px4ctrl/takeoff_land", 10);
    fly_trigger_pub_ = nh_.advertise<std_msgs::Bool>("/px4ctrl/fly_trigger", 10);
    emergency_stop_pub_ = nh_.advertise<std_msgs::Bool>("/px4ctrl/emergency_stop", 10);
    
    // 状态更新定时器
    status_timer_ = new QTimer(this);
    connect(status_timer_, &QTimer::timeout, this, &DroneControlPanel::updateStatus);
    status_timer_->start(100); // 10Hz更新
    
    // 控制指令发布定时器 - 关键修复：必须持续发送命令
    control_timer_ = new QTimer(this);
    connect(control_timer_, &QTimer::timeout, this, &DroneControlPanel::publishControlCommand);
    control_timer_->start(50); // 20Hz控制更新 - 非常重要！
    
    logMessage("UAV0拦截控制系统初始化完成");
}
// 添加确保OFFBOARD模式和解锁的辅助函数
// OFFBOARD控制辅助函数
bool DroneControlPanel::ensure_offboard_and_armed_uav0()
{
    // 检查连接状态
    if (!uav0_current_state_.connected) {
        logMessage("错误：UAV0未连接到FCU");
        return false;
    }
    
    // 预流：发送当前位置保持，防止位置跳变
    double current_yaw = 0.0;
    logMessage("UAV0开始预流，发送当前位置保持指令...");
    
    // 预流50次，确保PX4接收到足够的setpoint
    for (int i = 0; i < 50; ++i) {
        send_position_target_uav0(
            uav0_current_pose_.pose.position.x,
            uav0_current_pose_.pose.position.y, 
            uav0_current_pose_.pose.position.z,
            current_yaw
        );
        ros::Duration(0.02).sleep();
        ros::spinOnce();
    }

    // 切换到OFFBOARD模式
    mavros_msgs::SetMode mode_cmd; 
    mode_cmd.request.custom_mode = "OFFBOARD";
    if (!(uav0_set_mode_client_.call(mode_cmd) && mode_cmd.response.mode_sent)) {
        logMessage("UAV0无法切换到OFFBOARD模式");
        return false;
    }
    
    logMessage("UAV0已切换到OFFBOARD模式");

    // 解锁无人机
    if (!uav0_current_state_.armed) {
        mavros_msgs::CommandBool arm_cmd; 
        arm_cmd.request.value = true;
        if (!(uav0_arming_client_.call(arm_cmd) && arm_cmd.response.success)) {
            logMessage("UAV0无法解锁，请检查EKF状态");
            return false;
        }
        logMessage("UAV0已解锁");
    }
    
    return true;
}
void DroneControlPanel::send_position_target_uav0(double x, double y, double z, double yaw_rad)
{
    mavros_msgs::PositionTarget p;
    p.header.stamp = ros::Time::now();
    p.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;

    // 仅使用位置 + yaw控制
    p.type_mask =
        mavros_msgs::PositionTarget::IGNORE_VX |
        mavros_msgs::PositionTarget::IGNORE_VY |
        mavros_msgs::PositionTarget::IGNORE_VZ |
        mavros_msgs::PositionTarget::IGNORE_AFX |
        mavros_msgs::PositionTarget::IGNORE_AFY |
        mavros_msgs::PositionTarget::IGNORE_AFZ |
        mavros_msgs::PositionTarget::FORCE |
        mavros_msgs::PositionTarget::IGNORE_YAW_RATE;

    p.position.x = x;
    p.position.y = y;
    p.position.z = z;
    p.yaw = yaw_rad;

    uav0_raw_sp_pub_.publish(p);
}

void DroneControlPanel::send_velocity_target_uav0(double vx, double vy, double vz, double yaw_rad)
{
    mavros_msgs::PositionTarget p;
    p.header.stamp = ros::Time::now();
    p.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;

    // 仅使用速度 + yaw控制
    p.type_mask =
        mavros_msgs::PositionTarget::IGNORE_PX |
        mavros_msgs::PositionTarget::IGNORE_PY |
        mavros_msgs::PositionTarget::IGNORE_PZ |
        mavros_msgs::PositionTarget::IGNORE_AFX |
        mavros_msgs::PositionTarget::IGNORE_AFY |
        mavros_msgs::PositionTarget::IGNORE_AFZ |
        mavros_msgs::PositionTarget::FORCE |
        mavros_msgs::PositionTarget::IGNORE_YAW_RATE;

    p.velocity.x = vx;
    p.velocity.y = vy;
    p.velocity.z = vz;
    p.yaw = yaw_rad;

    uav0_raw_sp_pub_.publish(p);
}

void DroneControlPanel::setupConnections()
{
    // 按钮连接
    connect(takeoff_button_, &QPushButton::clicked, this, &DroneControlPanel::onTakeoffClicked);
    connect(land_button_, &QPushButton::clicked, this, &DroneControlPanel::onLandClicked);
    connect(start_intercept_button_, &QPushButton::clicked, this, &DroneControlPanel::onStartInterceptClicked);
    connect(stop_intercept_button_, &QPushButton::clicked, this, &DroneControlPanel::onStopInterceptClicked);
    connect(emergency_stop_button_, &QPushButton::clicked, this, &DroneControlPanel::onEmergencyStopClicked);
    connect(arm_button_, &QPushButton::clicked, this, &DroneControlPanel::onArmClicked);
    connect(disarm_button_, &QPushButton::clicked, this, &DroneControlPanel::onDisarmClicked);
    connect(hover_mode_button_, &QPushButton::clicked, this, &DroneControlPanel::onHoverModeClicked);
    
    // 参数连接
    connect(takeoff_height_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onTakeoffHeightChanged);
    connect(intercept_distance_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onInterceptDistanceChanged);
    connect(intercept_speed_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onInterceptSpeedChanged);
}

// 修改状态机更新函数，添加视觉跟踪处理
void DroneControlPanel::updateInterceptFSM()
{
    ros::Time now = ros::Time::now();
    
    // 检查UAV1目标是否丢失
    if ((now - uav1_last_pose_time_).toSec() > 2.0) {
        target_detected_ = false;
        target_lost_count_++;
    } else {
        target_detected_ = true;
        target_lost_count_ = 0;
    }
    
    switch (intercept_mode_) {
    case MANUAL_CTRL:
        handleManualCtrlState();
        break;
        
    case AUTO_HOVER:
        handleAutoHoverState();
        break;
        
    case INTERCEPT_APPROACH:
        handleInterceptApproachState();
        break;
        
    case INTERCEPT_HOLD:
        handleInterceptHoldState();
        break;
        
    case AUTO_TAKEOFF:
        handleAutoTakeoffState();
        break;
        
    case AUTO_LAND:
        handleAutoLandState();
        break;
        
    case EMERGENCY:
        handleEmergencyState();
        break;
        
    case VISUAL_TRACKING:
        handleVisualTrackingState();
        break;
    }
    
    updateModeDisplay();
}

void DroneControlPanel::handleManualCtrlState()
{
    // 手动控制状态
    if (!is_connected_) {
        return;
    }
    
    // 可以切换到自动悬停或起飞
    if (is_flying_ && is_armed_) {
        // 已经在飞行中，可以切换到悬停
    }
}

void DroneControlPanel::handleAutoHoverState()
{
    if (!is_connected_ || !is_armed_) {
        intercept_mode_ = MANUAL_CTRL;
        logMessage("连接丢失或未解锁，切换到手动模式");
        return;
    }
    
    if (!is_flying_) {
        intercept_mode_ = MANUAL_CTRL;
        logMessage("无人机着陆，切换到手动模式");
        return;
    }
    
    // 保持悬停位置
    if (!hover_position_set_) {
        hover_target_ = uav0_current_pose_;
        hover_position_set_ = true;
        logMessage("设置悬停位置");
    }
    
    desired_pose_ = hover_target_;
}

void DroneControlPanel::handleInterceptApproachState()
{
    if (!is_connected_ || !is_armed_ || !is_flying_) {
        intercept_mode_ = MANUAL_CTRL;
        logMessage("系统状态异常，停止拦截");
        return;
    }
    
    if (!target_detected_ || target_lost_count_ > 40) { // 2秒无目标
        intercept_mode_ = AUTO_HOVER;
        hover_position_set_ = false;
        logMessage("目标丢失，切换到悬停模式");
        return;
    }
    
    // 计算拦截位置和策略
    calculateInterceptTrajectory();
    
    // 检查是否到达拦截位置
    double distance_to_target = calculateDistanceToTarget();
    if (distance_to_target <= intercept_distance_) {
        intercept_mode_ = INTERCEPT_HOLD;
        logMessage(QString("到达拦截位置，距离目标: %1m").arg(distance_to_target, 0, 'f', 2));
    }
}

void DroneControlPanel::handleInterceptHoldState()
{
    if (!is_connected_ || !is_armed_ || !is_flying_) {
        intercept_mode_ = MANUAL_CTRL;
        logMessage("系统状态异常，停止拦截");
        return;
    }
    
    if (!target_detected_ || target_lost_count_ > 40) {
        intercept_mode_ = AUTO_HOVER;
        hover_position_set_ = false;
        logMessage("目标丢失，切换到悬停模式");
        return;
    }
    
    // 保持与目标的相对位置
    maintainInterceptPosition();
    
    // 如果目标逃逸，重新进入追踪模式
    double distance_to_target = calculateDistanceToTarget();
    if (distance_to_target > intercept_distance_ * 1.5) {
        intercept_mode_ = INTERCEPT_APPROACH;
        logMessage("目标逃逸，重新开始拦截");
    }
}

// 修改自动起飞状态处理
void DroneControlPanel::handleAutoTakeoffState()
{
    if (!uav0_auto_takeoff_active_) {
        return;
    }
    
    // 检查系统状态
    if (!uav0_current_state_.connected || !uav0_current_state_.armed) {
        uav0_auto_takeoff_active_ = false;
        intercept_mode_ = MANUAL_CTRL;
        logMessage("UAV0连接丢失或被锁定，停止自动起飞");
        return;
    }
    
    // 检查是否到达目标高度
    double current_height = uav0_current_pose_.pose.position.z;
    double target_height = uav0_takeoff_target_.pose.position.z;
    
    if (current_height >= target_height - 0.2) {
        // 到达目标高度，完成起飞
        uav0_auto_takeoff_active_ = false;
        intercept_mode_ = AUTO_HOVER;
        hover_position_set_ = false;
        logMessage(QString("UAV0起飞完成，到达目标高度 %1m，切换到悬停模式").arg(target_height));
        return;
    }
    
    // 检查超时（30秒）
    if ((ros::Time::now() - uav0_takeoff_start_time_).toSec() > 30.0) {
        uav0_auto_takeoff_active_ = false;
        intercept_mode_ = AUTO_HOVER;
        hover_position_set_ = false;
        logMessage("UAV0起飞超时，切换到悬停模式");
        return;
    }
    
    // 设置期望位置为起飞目标（publishControlCommand会持续发送）
    desired_pose_ = uav0_takeoff_target_;
    desired_pose_.header.stamp = ros::Time::now();
}


void DroneControlPanel::handleAutoLandState()
{
    // 降落逻辑
    if (uav0_current_pose_.pose.position.z <= 0.1) {
        intercept_mode_ = MANUAL_CTRL;
        logMessage("降落完成");
    }
}

void DroneControlPanel::handleEmergencyState()
{
    // 紧急停止状态
    desired_pose_ = uav0_current_pose_; // 保持当前位置
    logMessage("紧急停止状态");
}

void DroneControlPanel::calculateInterceptTrajectory()
{
    if (!target_detected_) return;
    
    // 计算UAV1的运动趋势
    static geometry_msgs::Point last_uav1_pos = uav1_current_pose_.pose.position;
    static ros::Time last_calc_time = ros::Time::now();
    
    ros::Time now = ros::Time::now();
    double dt = (now - last_calc_time).toSec();
    
    if (dt > 0.1) { // 每100ms计算一次
        // 计算UAV1速度
        uav1_velocity_.x = (uav1_current_pose_.pose.position.x - last_uav1_pos.x) / dt;
        uav1_velocity_.y = (uav1_current_pose_.pose.position.y - last_uav1_pos.y) / dt;
        uav1_velocity_.z = (uav1_current_pose_.pose.position.z - last_uav1_pos.z) / dt;
        
        last_uav1_pos = uav1_current_pose_.pose.position;
        last_calc_time = now;
    }
    
    // 预测拦截点
    double prediction_time = 2.0; // 预测2秒后的位置
    geometry_msgs::Point predicted_pos;
    predicted_pos.x = uav1_current_pose_.pose.position.x + uav1_velocity_.x * prediction_time;
    predicted_pos.y = uav1_current_pose_.pose.position.y + uav1_velocity_.y * prediction_time;
    predicted_pos.z = uav1_current_pose_.pose.position.z + uav1_velocity_.z * prediction_time;
    
    // 计算拦截位置（在预测位置前方）
    double speed_ratio = intercept_speed_ / 3.0; // 假设UAV1最大速度3m/s
    
    desired_pose_.pose.position.x = predicted_pos.x;
    desired_pose_.pose.position.y = predicted_pos.y; 
    desired_pose_.pose.position.z = predicted_pos.z;
    
    // 设置朝向目标
    double yaw = atan2(uav1_current_pose_.pose.position.y - uav0_current_pose_.pose.position.y,
                       uav1_current_pose_.pose.position.x - uav0_current_pose_.pose.position.x);
    
    desired_pose_.pose.orientation.x = 0;
    desired_pose_.pose.orientation.y = 0;
    desired_pose_.pose.orientation.z = sin(yaw/2);
    desired_pose_.pose.orientation.w = cos(yaw/2);
    
    desired_pose_.header.stamp = ros::Time::now();
    desired_pose_.header.frame_id = "map";
}

void DroneControlPanel::maintainInterceptPosition()
{
    // 保持与目标的相对位置，形成拦截态势
    double offset_x = -intercept_distance_; // 在目标前方
    double offset_y = 0.0;
    double offset_z = 0.5; // 稍微高一点
    
    desired_pose_.pose.position.x = uav1_current_pose_.pose.position.x + offset_x;
    desired_pose_.pose.position.y = uav1_current_pose_.pose.position.y + offset_y;
    desired_pose_.pose.position.z = uav1_current_pose_.pose.position.z + offset_z;
    
    // 朝向目标
    double yaw = atan2(uav1_current_pose_.pose.position.y - desired_pose_.pose.position.y,
                       uav1_current_pose_.pose.position.x - desired_pose_.pose.position.x);
    
    desired_pose_.pose.orientation.x = 0;
    desired_pose_.pose.orientation.y = 0;
    desired_pose_.pose.orientation.z = sin(yaw/2);
    desired_pose_.pose.orientation.w = cos(yaw/2);
    
    desired_pose_.header.stamp = ros::Time::now();
    desired_pose_.header.frame_id = "map";
}

double DroneControlPanel::calculateDistanceToTarget()
{
    if (!target_detected_) return 999.0;
    
    double dx = uav1_current_pose_.pose.position.x - uav0_current_pose_.pose.position.x;
    double dy = uav1_current_pose_.pose.position.y - uav0_current_pose_.pose.position.y;
    double dz = uav1_current_pose_.pose.position.z - uav0_current_pose_.pose.position.z;
    
    return sqrt(dx*dx + dy*dy + dz*dz);
}

// 关键修复：持续发布控制命令
void DroneControlPanel::publishControlCommand()
{
    // 检查是否需要发布控制命令
    if (intercept_mode_ == MANUAL_CTRL || intercept_mode_ == EMERGENCY) {
        return;
    }
    
    // 确保在OFFBOARD模式下才发布命令
    if (uav0_current_state_.mode != "OFFBOARD") {
        return;
    }
    
    // 自动起飞状态的特殊处理
    if (uav0_auto_takeoff_active_ && intercept_mode_ == AUTO_TAKEOFF) {
        // 持续发送起飞目标位置 - 这是关键修复
        send_position_target_uav0(
            uav0_takeoff_target_.pose.position.x,
            uav0_takeoff_target_.pose.position.y,
            uav0_takeoff_target_.pose.position.z,
            0.0  // 偏航角保持为0
        );
        return;
    }
    
    // 视觉跟踪模式
    if (intercept_mode_ == VISUAL_TRACKING) {
        if (visual_target_detected_) {
            send_position_target_uav0(
                visual_target_pose_.pose.position.x,
                visual_target_pose_.pose.position.y,
                visual_target_pose_.pose.position.z,
                0.0
            );
        } else {
            // 视觉目标丢失，保持当前位置
            send_position_target_uav0(
                uav0_current_pose_.pose.position.x,
                uav0_current_pose_.pose.position.y,
                uav0_current_pose_.pose.position.z,
                0.0
            );
        }
        return;
    }
    
    // 其他状态的控制指令发布
    if (desired_pose_.header.stamp.toSec() > 0) {
        send_position_target_uav0(
            desired_pose_.pose.position.x,
            desired_pose_.pose.position.y,
            desired_pose_.pose.position.z,
            0.0
        );
    }
}

/// 修改模式显示，添加视觉跟踪状态
void DroneControlPanel::updateModeDisplay()
{
    QString mode_text;
    QString style;
    
    switch (intercept_mode_) {
    case MANUAL_CTRL:
        mode_text = "模式: 手动控制";
        style = "QLabel { color: blue; font-weight: bold; font-size: 14px; }";
        break;
    case AUTO_HOVER:
        mode_text = "模式: 自动悬停";
        style = "QLabel { color: green; font-weight: bold; font-size: 14px; }";
        break;
    case INTERCEPT_APPROACH:
        mode_text = "模式: 拦截接近";
        style = "QLabel { color: orange; font-weight: bold; font-size: 14px; }";
        break;
    case INTERCEPT_HOLD:
        mode_text = "模式: 拦截保持";
        style = "QLabel { color: red; font-weight: bold; font-size: 14px; }";
        break;
    case AUTO_TAKEOFF:
        if (uav0_auto_takeoff_active_) {
            double progress = (uav0_current_pose_.pose.position.z / takeoff_height_) * 100.0;
            mode_text = QString("模式: 自动起飞 (%1%)").arg(progress, 0, 'f', 1);
        } else {
            mode_text = "模式: 自动起飞";
        }
        style = "QLabel { color: purple; font-weight: bold; font-size: 14px; }";
        break;
    case AUTO_LAND:
        mode_text = "模式: 自动降落";
        style = "QLabel { color: brown; font-weight: bold; font-size: 14px; }";
        break;
    case EMERGENCY:
        mode_text = "模式: 紧急停止";
        style = "QLabel { color: red; font-weight: bold; font-size: 14px; background-color: yellow; }";
        break;
    case VISUAL_TRACKING:
        mode_text = QString("模式: 视觉跟踪 (%1)").arg(visual_target_detected_ ? "锁定" : "搜索");
        style = "QLabel { color: cyan; font-weight: bold; font-size: 14px; }";
        break;
    }
    
    intercept_mode_label_->setText(mode_text);
    intercept_mode_label_->setStyleSheet(style);
}

// 修改后的起飞函数
void DroneControlPanel::onTakeoffClicked()
{
    if (!is_connected_) {
        logMessage("错误: UAV0未连接!");
        return;
    }
    
    if (is_flying_) {
        logMessage("UAV0已经在飞行中");
        return;
    }
    
    takeoff_height_ = takeoff_height_spinbox_->value();
    
    // 检查高度是否合理
    if (takeoff_height_ < 0.5 || takeoff_height_ > 10.0) {
        logMessage("错误：起飞高度必须在0.5-10.0米之间");
        return;
    }
    
    // 确保切换到OFFBOARD模式并解锁
    if (!ensure_offboard_and_armed_uav0()) {
        logMessage("UAV0切换OFFBOARD模式或解锁失败");
        return;
    }
    
    // 设置起飞目标位置（在当前位置基础上垂直上升）
    uav0_takeoff_target_ = uav0_current_pose_;
    uav0_takeoff_target_.pose.position.z = takeoff_height_;
    
    // 激活自动起飞
    uav0_auto_takeoff_active_ = true;
    intercept_mode_ = AUTO_TAKEOFF;
    uav0_takeoff_start_time_ = ros::Time::now();
    
    logMessage(QString("UAV0开始自动起飞到高度: %1m (使用OFFBOARD模式)").arg(takeoff_height_));
}

void DroneControlPanel::onLandClicked()
{
    if (!is_flying_) {
        logMessage("UAV0未在飞行状态");
        return;
    }
    
    mavros_msgs::CommandTOL srv;
    if (uav0_land_client_.call(srv) && srv.response.success) {
        intercept_mode_ = AUTO_LAND;
        logMessage("UAV0开始降落");
    } else {
        logMessage("UAV0降落命令失败");
    }
}

void DroneControlPanel::onStartInterceptClicked()
{
    if (!is_flying_) {
        logMessage("错误: 请先起飞!");
        return;
    }
    
    if (!target_detected_) {
        logMessage("警告: 未检测到UAV1，但仍然启动拦截模式");
    }
    
    // 切换到OFFBOARD模式
    mavros_msgs::SetMode srv;
    srv.request.custom_mode = "OFFBOARD";
    
    if (uav0_set_mode_client_.call(srv) && srv.response.mode_sent) {
        intercept_mode_ = INTERCEPT_APPROACH;
        is_intercepting_ = true;
        logMessage("开始拦截UAV1");
    } else {
        logMessage("切换到OFFBOARD模式失败");
    }
    
    updateButtonStates();
}

void DroneControlPanel::onStopInterceptClicked()
{
    intercept_mode_ = AUTO_HOVER;
    hover_position_set_ = false;
    is_intercepting_ = false;
    logMessage("停止拦截，切换到悬停模式");
    updateButtonStates();
}

void DroneControlPanel::onHoverModeClicked()
{
    if (!is_flying_) {
        logMessage("请先起飞");
        return;
    }
    
    // 切换到OFFBOARD模式并悬停
    mavros_msgs::SetMode srv;
    srv.request.custom_mode = "OFFBOARD";
    
    if (uav0_set_mode_client_.call(srv) && srv.response.mode_sent) {
        intercept_mode_ = AUTO_HOVER;
        hover_position_set_ = false;
        is_intercepting_ = false;
        logMessage("切换到悬停模式");
    } else {
        logMessage("切换到OFFBOARD模式失败");
    }
    
    updateButtonStates();
}

void DroneControlPanel::onEmergencyStopClicked()
{
    std_msgs::Bool emergency_msg;
    emergency_msg.data = true;
    emergency_stop_pub_.publish(emergency_msg);
    
    intercept_mode_ = EMERGENCY;
    is_intercepting_ = false;
    logMessage("紧急停止已触发!");
    updateButtonStates();
}

void DroneControlPanel::onArmClicked()
{
    mavros_msgs::CommandBool srv;
    srv.request.value = true;
    
    if (uav0_arming_client_.call(srv) && srv.response.success) {
        logMessage("UAV0解锁成功");
    } else {
        logMessage("UAV0解锁失败");
    }
}

void DroneControlPanel::onDisarmClicked()
{
    mavros_msgs::CommandBool srv;
    srv.request.value = false;
    
    if (uav0_arming_client_.call(srv) && srv.response.success) {
        intercept_mode_ = MANUAL_CTRL;
        is_intercepting_ = false;
        logMessage("UAV0上锁成功");
    } else {
        logMessage("UAV0上锁失败");
    }
    updateButtonStates();
}

void DroneControlPanel::onTakeoffHeightChanged(double height)
{
    takeoff_height_ = height;
    logMessage(QString("起飞高度设置为: %1m").arg(height));
}

void DroneControlPanel::onInterceptDistanceChanged(double distance)
{
    intercept_distance_ = distance;
    logMessage(QString("拦截距离设置为: %1m").arg(distance));
}

void DroneControlPanel::onInterceptSpeedChanged(double speed)
{
    intercept_speed_ = speed;
    logMessage(QString("拦截速度设置为: %1m/s").arg(speed));
}

// ROS回调函数
void DroneControlPanel::uav0StateCallback(const mavros_msgs::State::ConstPtr& msg)
{
    uav0_current_state_ = *msg;
    is_connected_ = msg->connected;
    is_armed_ = msg->armed;
    current_flight_mode_ = QString::fromStdString(msg->mode);
}

void DroneControlPanel::uav0OdomCallback(const nav_msgs::Odometry::ConstPtr& msg)
{
    uav0_current_odom_ = *msg;
    current_altitude_ = msg->pose.pose.position.z;
    is_flying_ = (current_altitude_ > 0.2);
}

void DroneControlPanel::uav0PoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    uav0_current_pose_ = *msg;
}

void DroneControlPanel::uav1PoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    uav1_current_pose_ = *msg;
    uav1_last_pose_time_ = ros::Time::now();
    target_detected_ = true;
}

void DroneControlPanel::uav1StateCallback(const mavros_msgs::State::ConstPtr& msg)
{
    uav1_current_state_ = *msg;
}

// 辅助函数
void DroneControlPanel::updateButtonStates()
{
    takeoff_button_->setEnabled(is_connected_ && !is_flying_);
    land_button_->setEnabled(is_flying_);
    start_intercept_button_->setEnabled(is_flying_ && !is_intercepting_);
    stop_intercept_button_->setEnabled(is_intercepting_);
    hover_mode_button_->setEnabled(is_flying_);
    arm_button_->setEnabled(is_connected_ && !is_armed_);
    disarm_button_->setEnabled(is_connected_ && is_armed_);
}

// 更新状态显示
void DroneControlPanel::updateStatus()
{
    // 更新状态标签
    connection_status_label_->setText(is_connected_ ? "已连接" : "未连接");
    setStatusColor(connection_status_label_, is_connected_ ? "green" : "red");
    
    flight_mode_label_->setText(current_flight_mode_);
    
    armed_status_label_->setText(is_armed_ ? "已解锁" : "已上锁");
    setStatusColor(armed_status_label_, is_armed_ ? "green" : "red");
    
    altitude_label_->setText(QString("%1 m").arg(current_altitude_, 0, 'f', 2));
    
    // 更新位置信息
    if (uav0_current_pose_.header.stamp.toSec() > 0) {
        position_label_->setText(QString("(%.2f, %.2f, %.2f)")
            .arg(uav0_current_pose_.pose.position.x)
            .arg(uav0_current_pose_.pose.position.y)
            .arg(uav0_current_pose_.pose.position.z));
    }
    
    // 更新UAV1状态
    target_uav1_status_label_->setText(target_detected_ ? "UAV1: 已检测到" : "UAV1: 未检测到");
    setStatusColor(target_uav1_status_label_, target_detected_ ? "green" : "gray");
    
    // 更新视觉状态
    visual_status_label_->setText(visual_target_detected_ ? "视觉: 目标锁定" : "视觉: 搜索中");
    setStatusColor(visual_status_label_, visual_target_detected_ ? "green" : "orange");
    
    // 更新视觉信息
    if (visual_target_detected_) {
        visual_position_label_->setText(QString("(%.2f, %.2f, %.2f)")
            .arg(visual_kalman_pose_.position.x)
            .arg(visual_kalman_pose_.position.y)
            .arg(visual_kalman_pose_.position.z));
        visual_pixel_label_->setText(QString("(%.0f, %.0f)")
            .arg(visual_pixel_pose_.position.x)
            .arg(visual_pixel_pose_.position.y));
        visual_depth_label_->setText(QString("%.2f m").arg(visual_kalman_pose_.position.z));
    } else {
        visual_position_label_->setText("--");
        visual_pixel_label_->setText("--");
        visual_depth_label_->setText("--");
    }
    
    if (target_detected_) {
        target_position_label_->setText(QString("(%.2f, %.2f, %.2f)")
            .arg(uav1_current_pose_.pose.position.x)
            .arg(uav1_current_pose_.pose.position.y)
            .arg(uav1_current_pose_.pose.position.z));
            
        double distance = calculateDistanceToTarget();
        intercept_distance_label_->setText(QString("拦截距离: %.2f m").arg(distance));
    } else {
        target_position_label_->setText("--");
        intercept_distance_label_->setText("拦截距离: -- m");
    }
}

void DroneControlPanel::setStatusColor(QLabel* label, const QString& color)
{
    label->setStyleSheet(QString("QLabel { color: %1; font-weight: bold; }").arg(color));
}

void DroneControlPanel::logMessage(const QString& message)
{
    QString timestamp = QTime::currentTime().toString("hh:mm:ss");
    QString formatted_message = QString("[%1] %2").arg(timestamp).arg(message);
    
    log_text_->append(formatted_message);
    
    // 限制日志行数
    if (log_text_->document()->blockCount() > 100) {
        QTextCursor cursor = log_text_->textCursor();
        cursor.movePosition(QTextCursor::Start);
        cursor.select(QTextCursor::BlockUnderCursor);
        cursor.removeSelectedText();
    }
    
    // 滚动到底部
    log_text_->moveCursor(QTextCursor::End);
    
    // 同时输出到ROS日志
    ROS_INFO_STREAM("[DroneInterceptPanel] " << message.toStdString());
}

void DroneControlPanel::load(const rviz::Config& config)
{
    rviz::Panel::load(config);
    
    float takeoff_height;
    if (config.mapGetFloat("takeoff_height", &takeoff_height)) {
        takeoff_height_spinbox_->setValue(takeoff_height);
    }
    
    float intercept_distance;
    if (config.mapGetFloat("intercept_distance", &intercept_distance)) {
        intercept_distance_spinbox_->setValue(intercept_distance);
    }
    
    float intercept_speed;
    if (config.mapGetFloat("intercept_speed", &intercept_speed)) {
        intercept_speed_spinbox_->setValue(intercept_speed);
    }
}

void DroneControlPanel::save(rviz::Config config) const
{
    rviz::Panel::save(config);
    config.mapSetValue("takeoff_height", takeoff_height_spinbox_->value());
    config.mapSetValue("intercept_distance", intercept_distance_spinbox_->value());
    config.mapSetValue("intercept_speed", intercept_speed_spinbox_->value());
}
// 视觉回调函数
void DroneControlPanel::visualKalmanCallback(const geometry_msgs::Pose::ConstPtr& msg)
{
    visual_kalman_pose_ = *msg;
    visual_last_detection_time_ = ros::Time::now();
    
    // 处理视觉检测结果
    if (visual_tracking_enabled_) {
        processVisualDetection(*msg);
    }
}

void DroneControlPanel::visualPixelCallback(const geometry_msgs::Pose::ConstPtr& msg)
{
    visual_pixel_pose_ = *msg;
}

void DroneControlPanel::processVisualDetection(const geometry_msgs::Pose& visual_pose)
{
    // 检查视觉数据是否有效
    if (std::abs(visual_pose.position.z) < 0.1) {
        visual_target_detected_ = false;
        return;
    }
    
    visual_target_detected_ = true;
    
    // 将相机坐标系下的目标位置转换为无人机本体坐标系
    // 假设相机朝前安装，x轴向前，y轴向左，z轴向上
    // 需要根据实际的相机安装方向调整
    visual_target_pose_.header.stamp = ros::Time::now();
    visual_target_pose_.header.frame_id = "base_link";
    
    // 相机坐标转换为无人机坐标（需要根据实际安装调整）
    double target_distance = 2.0; // 保持2米距离
    double camera_x = visual_pose.position.x;
    double camera_y = visual_pose.position.y;
    double camera_z = visual_pose.position.z;
    
    // 简单的比例控制，保持在目标前方2米
    visual_target_pose_.pose.position.x = uav0_current_pose_.pose.position.x + camera_z - target_distance;
    visual_target_pose_.pose.position.y = uav0_current_pose_.pose.position.y - camera_x * 0.5;
    visual_target_pose_.pose.position.z = uav0_current_pose_.pose.position.z - camera_y * 0.5;
    
    // 限制高度变化
    visual_target_pose_.pose.position.z = std::max(1.0, std::min(5.0, visual_target_pose_.pose.position.z));
}

// 视觉跟踪按钮回调
void DroneControlPanel::onStartVisualTrackingClicked()
{
    if (!is_flying_) {
        logMessage("错误: 请先起飞!");
        return;
    }
    
    if (!visual_tracking_enabled_checkbox_->isChecked()) {
        logMessage("错误: 请先启用视觉跟踪功能!");
        return;
    }
    
    // 切换到OFFBOARD模式
    mavros_msgs::SetMode srv;
    srv.request.custom_mode = "OFFBOARD";
    
    if (uav0_set_mode_client_.call(srv) && srv.response.mode_sent) {
        intercept_mode_ = VISUAL_TRACKING;
        visual_tracking_enabled_ = true;
        logMessage("开始视觉跟踪模式");
    } else {
        logMessage("切换到OFFBOARD模式失败");
    }
    
    updateButtonStates();
}

void DroneControlPanel::onStopVisualTrackingClicked()
{
    intercept_mode_ = AUTO_HOVER;
    hover_position_set_ = false;
    visual_tracking_enabled_ = false;
    logMessage("停止视觉跟踪，切换到悬停模式");
    updateButtonStates();
}

void DroneControlPanel::onVisualTrackingEnabledChanged(bool enabled)
{
    visual_tracking_enabled_ = enabled;
    if (enabled) {
        logMessage("视觉跟踪功能已启用");
    } else {
        logMessage("视觉跟踪功能已禁用");
    }
}
// 修改状态机处理，添加视觉跟踪状态
void DroneControlPanel::handleVisualTrackingState()
{
    if (!is_connected_ || !is_armed_ || !is_flying_) {
        intercept_mode_ = MANUAL_CTRL;
        visual_tracking_enabled_ = false;
        logMessage("系统状态异常，停止视觉跟踪");
        return;
    }
    
    // 检查视觉目标是否丢失
    ros::Time now = ros::Time::now();
    if ((now - visual_last_detection_time_).toSec() > 2.0) {
        visual_target_detected_ = false;
        visual_lost_count_++;
    } else {
        visual_target_detected_ = true;
        visual_lost_count_ = 0;
    }
    
    if (visual_lost_count_ > 40) { // 2秒无视觉目标
        intercept_mode_ = AUTO_HOVER;
        hover_position_set_ = false;
        logMessage("视觉目标丢失，切换到悬停模式");
        return;
    }
    
    // 更新视觉跟踪目标
    updateVisualTrackingTarget();
}
void DroneControlPanel::updateVisualTrackingTarget()
{
    if (!visual_target_detected_) {
        return;
    }
    
    // 设置期望位置
    desired_pose_ = visual_target_pose_;
    desired_pose_.header.stamp = ros::Time::now();
}


} // namespace drone_control_rviz_plugin

// 注册插件
PLUGINLIB_EXPORT_CLASS(drone_control_rviz_plugin::DroneControlPanel, rviz::Panel)