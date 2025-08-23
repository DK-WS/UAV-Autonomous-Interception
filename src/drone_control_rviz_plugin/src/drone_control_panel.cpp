#include "drone_control_rviz_plugin/drone_control_panel.h"
#include <pluginlib/class_list_macros.h>
#include <QTime>

namespace drone_control_rviz_plugin
{

DroneControlPanel::DroneControlPanel(QWidget* parent)
    : rviz::Panel(parent)
    , intercept_mode_(MANUAL_CTRL)
    , is_connected_(false)
    , is_armed_(false)
    , is_flying_(false)
    , hover_target_set_(false)
    , visual_target_detected_(false)
    , takeoff_height_(2.0)
    , current_altitude_(0.0)
    , target_hover_yaw_(0.0)
    , debug_counter_(0)
{
    initializeUI();
    initializeROS();
    setupConnections();
    
    // 状态机更新定时器
    fsm_timer_ = new QTimer(this);
    connect(fsm_timer_, &QTimer::timeout, this, &DroneControlPanel::updateFSM);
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
    
    // 1. 系统状态组
    status_group_ = new QGroupBox("系统状态");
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
    
    status_layout->addWidget(new QLabel("当前模式:"), 5, 0);
    mode_status_label_ = new QLabel("手动控制");
    mode_status_label_->setStyleSheet("QLabel { color: blue; font-weight: bold; font-size: 14px; }");
    status_layout->addWidget(mode_status_label_, 5, 1);
    
    status_group_->setLayout(status_layout);
    
    // 2. 视觉信息组
    visual_info_group_ = new QGroupBox("视觉检测信息");
    QGridLayout* visual_layout = new QGridLayout;
    
    visual_layout->addWidget(new QLabel("视觉状态:"), 0, 0);
    visual_status_label_ = new QLabel("未检测到目标");
    visual_status_label_->setStyleSheet("QLabel { color: gray; font-weight: bold; }");
    visual_layout->addWidget(visual_status_label_, 0, 1);
    
    visual_layout->addWidget(new QLabel("相对位置:"), 1, 0);
    visual_position_label_ = new QLabel("--");
    visual_layout->addWidget(visual_position_label_, 1, 1);
    
    visual_layout->addWidget(new QLabel("像素偏差:"), 2, 0);
    visual_pixel_label_ = new QLabel("--");
    visual_layout->addWidget(visual_pixel_label_, 2, 1);
    
    visual_layout->addWidget(new QLabel("目标深度:"), 3, 0);
    visual_depth_label_ = new QLabel("--");
    visual_layout->addWidget(visual_depth_label_, 3, 1);
    
    visual_info_group_->setLayout(visual_layout);
    
    // 3. 控制组
    control_group_ = new QGroupBox("飞行控制");
    QGridLayout* control_layout = new QGridLayout;
    
    // 基础控制按钮
    takeoff_button_ = new QPushButton("一键起飞");
    takeoff_button_->setStyleSheet("QPushButton { background-color: #4CAF50; color: white; font-weight: bold; padding: 10px; }");
    control_layout->addWidget(takeoff_button_, 0, 0);
    
    land_button_ = new QPushButton("安全降落");
    land_button_->setStyleSheet("QPushButton { background-color: #2196F3; color: white; font-weight: bold; padding: 10px; }");
    control_layout->addWidget(land_button_, 0, 1);
    
    // 模式切换按钮
    hover_mode_button_ = new QPushButton("悬停模式");
    hover_mode_button_->setStyleSheet("QPushButton { background-color: #9C27B0; color: white; font-weight: bold; padding: 10px; }");
    control_layout->addWidget(hover_mode_button_, 1, 0);
    
    intercept_mode_button_ = new QPushButton("拦截模式");
    intercept_mode_button_->setStyleSheet("QPushButton { background-color: #FF9800; color: white; font-weight: bold; padding: 10px; }");
    control_layout->addWidget(intercept_mode_button_, 1, 1);
    
    position_mode_button_ = new QPushButton("定点模式");
    position_mode_button_->setStyleSheet("QPushButton { background-color: #607D8B; color: white; font-weight: bold; padding: 10px; }");
    control_layout->addWidget(position_mode_button_, 2, 0);
    
    emergency_stop_button_ = new QPushButton("紧急停止");
    emergency_stop_button_->setStyleSheet("QPushButton { background-color: #f44336; color: white; font-weight: bold; padding: 10px; }");
    control_layout->addWidget(emergency_stop_button_, 2, 1);
    
    // 解锁控制
    arm_button_ = new QPushButton("解锁");
    arm_button_->setStyleSheet("QPushButton { background-color: #8BC34A; color: white; font-weight: bold; padding: 8px; }");
    control_layout->addWidget(arm_button_, 3, 0);
    
    disarm_button_ = new QPushButton("上锁");
    disarm_button_->setStyleSheet("QPushButton { background-color: #9E9E9E; color: white; font-weight: bold; padding: 8px; }");
    control_layout->addWidget(disarm_button_, 3, 1);
    
    control_group_->setLayout(control_layout);
    
    // 4. 参数设置组
    params_group_ = new QGroupBox("控制参数");
    QGridLayout* params_layout = new QGridLayout;
    
    // 起飞高度
    params_layout->addWidget(new QLabel("起飞高度 (m):"), 0, 0);
    takeoff_height_spinbox_ = new QDoubleSpinBox;
    takeoff_height_spinbox_->setRange(0.5, 10.0);
    takeoff_height_spinbox_->setSingleStep(0.1);
    takeoff_height_spinbox_->setValue(2.0);
    takeoff_height_spinbox_->setDecimals(1);
    params_layout->addWidget(takeoff_height_spinbox_, 0, 1);
    
    // 悬停位置X
    params_layout->addWidget(new QLabel("悬停位置X (m):"), 1, 0);
    hover_x_spinbox_ = new QDoubleSpinBox;
    hover_x_spinbox_->setRange(-100.0, 100.0);
    hover_x_spinbox_->setSingleStep(0.1);
    hover_x_spinbox_->setValue(0.0);
    hover_x_spinbox_->setDecimals(1);
    params_layout->addWidget(hover_x_spinbox_, 1, 1);
    
    // 悬停位置Y
    params_layout->addWidget(new QLabel("悬停位置Y (m):"), 2, 0);
    hover_y_spinbox_ = new QDoubleSpinBox;
    hover_y_spinbox_->setRange(-100.0, 100.0);
    hover_y_spinbox_->setSingleStep(0.1);
    hover_y_spinbox_->setValue(0.0);
    hover_y_spinbox_->setDecimals(1);
    params_layout->addWidget(hover_y_spinbox_, 2, 1);
    
    // 悬停偏航角
    params_layout->addWidget(new QLabel("悬停偏航角 (度):"), 3, 0);
    hover_yaw_spinbox_ = new QDoubleSpinBox;
    hover_yaw_spinbox_->setRange(-180.0, 180.0);
    hover_yaw_spinbox_->setSingleStep(5.0);
    hover_yaw_spinbox_->setValue(0.0);
    hover_yaw_spinbox_->setDecimals(1);
    params_layout->addWidget(hover_yaw_spinbox_, 3, 1);
    
    params_group_->setLayout(params_layout);
    
    // 5. 日志显示组
    log_group_ = new QGroupBox("系统日志");
    QVBoxLayout* log_layout = new QVBoxLayout;
    
    log_text_ = new QTextEdit;
    log_text_->setMaximumHeight(120);
    log_text_->setReadOnly(true);
    log_text_->setStyleSheet(
        "QTextEdit { "
        "background-color: #1e1e1e; "
        "color: #ffffff; "
        "font-family: 'Courier New', monospace; "
        "font-size: 9px; "
        "border: 1px solid #444444; "
        "}"
    );
    log_layout->addWidget(log_text_);
    
    log_group_->setLayout(log_layout);
    
    // 添加所有组到主布局
    main_layout_->addWidget(status_group_);
    main_layout_->addWidget(visual_info_group_);
    main_layout_->addWidget(control_group_);
    main_layout_->addWidget(params_group_);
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
    
    // 视觉系统订阅者
    visual_kalman_sub_ = nh_.subscribe("/cv_hsv/Image_center_kalman", 10,
        &DroneControlPanel::visualKalmanCallback, this);
    
    // 服务客户端
    uav0_arming_client_ = nh_.serviceClient<mavros_msgs::CommandBool>("/uav0/mavros/cmd/arming");
    uav0_set_mode_client_ = nh_.serviceClient<mavros_msgs::SetMode>("/uav0/mavros/set_mode");
    uav0_land_client_ = nh_.serviceClient<mavros_msgs::CommandTOL>("/uav0/mavros/cmd/land");
    
    // 发布者 - 速度控制
    uav0_velocity_pub_ = nh_.advertise<mavros_msgs::PositionTarget>("/uav0/mavros/setpoint_raw/local", 10);
    
    // 状态更新定时器
    status_timer_ = new QTimer(this);
    connect(status_timer_, &QTimer::timeout, this, &DroneControlPanel::updateStatus);
    status_timer_->start(100); // 10Hz更新
    
    // 控制指令发布定时器
    control_timer_ = new QTimer(this);
    connect(control_timer_, &QTimer::timeout, this, &DroneControlPanel::publishControlCommand);
    control_timer_->start(50); // 20Hz控制更新
    
    // 初始化状态
    intercept_mode_ = MANUAL_CTRL;
    hover_target_set_ = false;
    visual_target_detected_ = false;
    target_hover_position_ = geometry_msgs::Point();
    target_hover_yaw_ = 0.0;
    
    logMessage("UAV0拦截控制系统初始化完成");
}

void DroneControlPanel::setupConnections()
{
    // 控制按钮连接
    connect(takeoff_button_, &QPushButton::clicked, this, &DroneControlPanel::onTakeoffClicked);
    connect(land_button_, &QPushButton::clicked, this, &DroneControlPanel::onLandClicked);
    connect(hover_mode_button_, &QPushButton::clicked, this, &DroneControlPanel::onHoverModeClicked);
    connect(intercept_mode_button_, &QPushButton::clicked, this, &DroneControlPanel::onInterceptModeClicked);
    connect(position_mode_button_, &QPushButton::clicked, this, &DroneControlPanel::onPositionModeClicked);
    connect(emergency_stop_button_, &QPushButton::clicked, this, &DroneControlPanel::onEmergencyStopClicked);
    connect(arm_button_, &QPushButton::clicked, this, &DroneControlPanel::onArmClicked);
    connect(disarm_button_, &QPushButton::clicked, this, &DroneControlPanel::onDisarmClicked);
    
    // 参数连接
    connect(takeoff_height_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onTakeoffHeightChanged);
    connect(hover_x_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onHoverPositionXChanged);
    connect(hover_y_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onHoverPositionYChanged);
    connect(hover_yaw_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onHoverYawChanged);
}

// ==================== 状态机处理函数 ====================

void DroneControlPanel::updateFSM()
{
    // 检查视觉目标状态
    ros::Time now = ros::Time::now();
    if ((now - visual_last_detection_time_).toSec() > 1.0) {
        visual_target_detected_ = false;
    } else {
        visual_target_detected_ = true;
    }
    
    switch (intercept_mode_) {
    case MANUAL_CTRL:
        handleManualMode();
        break;
        
    case HOVER_MODE:
        handleHoverMode();
        break;
        
    case INTERCEPT_MODE:
        handleInterceptMode();
        break;
        
    case POSITION_MODE:
        handlePositionMode();
        break;
        
    case LANDING_MODE:
        handleLandingMode();
        break;
        
    case EMERGENCY:
        handleEmergencyMode();
        break;
    }
    
    updateModeDisplay();
}

void DroneControlPanel::handleManualMode()
{
    // 手动控制状态，不发送任何自动控制命令
}

void DroneControlPanel::handleHoverMode()
{
    if (!is_connected_) {
        intercept_mode_ = MANUAL_CTRL;
        logMessage("连接丢失，切换到手动模式");
        return;
    }
    
    // 确保切换到OFFBOARD模式并解锁
    if (!ensureOffboardAndArmed()) {
        return;
    }
    
    // 如果没有设置悬停目标，使用当前位置
    if (!hover_target_set_) {
        target_hover_position_.x = uav0_current_pose_.pose.position.x;
        target_hover_position_.y = uav0_current_pose_.pose.position.y;
        target_hover_position_.z = std::max(1.0, uav0_current_pose_.pose.position.z);
        target_hover_yaw_ = 0.0;
        hover_target_set_ = true;
        logMessage("设置当前位置为悬停目标");
    }
    
    // 发送悬停命令
    sendPositionTarget(target_hover_position_.x, target_hover_position_.y, 
                      target_hover_position_.z, target_hover_yaw_);
}

void DroneControlPanel::handleInterceptMode()
{
    if (!is_connected_ || !is_armed_) {
        intercept_mode_ = MANUAL_CTRL;
        logMessage("系统状态异常，停止拦截");
        return;
    }
    
    if (!visual_target_detected_) {
        // 目标丢失，切换到悬停模式
        intercept_mode_ = HOVER_MODE;
        hover_target_set_ = false;
        logMessage("视觉目标丢失，切换到悬停模式");
        return;
    }
    
    // 基于视觉的速度控制
    calculateVisualInterceptVelocity();
}

void DroneControlPanel::handlePositionMode()
{
    // 定点模式，不需要额外处理，PX4会自动处理
}

void DroneControlPanel::handleLandingMode()
{
    // 降落逻辑
    if (uav0_current_pose_.pose.position.z <= 0.1) {
        intercept_mode_ = MANUAL_CTRL;
        logMessage("降落完成");
    }
}

void DroneControlPanel::handleEmergencyMode()
{
    // 紧急停止状态，保持当前位置
    sendPositionTarget(
        uav0_current_pose_.pose.position.x,
        uav0_current_pose_.pose.position.y,
        uav0_current_pose_.pose.position.z,
        0.0
    );
}

// ==================== 控制函数 ====================

bool DroneControlPanel::ensureOffboardAndArmed()
{
    // 检查连接
    if (!uav0_current_state_.connected) {
        logMessage("错误：UAV0未连接到FCU");
        return false;
    }
    
    // 切换到OFFBOARD模式
    if (uav0_current_state_.mode != "OFFBOARD") {
        // 预流当前位置，防止跳变
        for (int i = 0; i < 30; ++i) {
            sendPositionTarget(
                uav0_current_pose_.pose.position.x,
                uav0_current_pose_.pose.position.y,
                uav0_current_pose_.pose.position.z,
                0.0
            );
            ros::Duration(0.02).sleep();
            ros::spinOnce();
        }
        
        mavros_msgs::SetMode mode_cmd;
        mode_cmd.request.custom_mode = "OFFBOARD";
        if (uav0_set_mode_client_.call(mode_cmd) && mode_cmd.response.mode_sent) {
            logMessage("UAV0切换到OFFBOARD模式");
        } else {
            logMessage("UAV0无法切换到OFFBOARD模式");
            return false;
        }
    }
    
    // 解锁
    if (!uav0_current_state_.armed) {
        mavros_msgs::CommandBool arm_cmd;
        arm_cmd.request.value = true;
        if (uav0_arming_client_.call(arm_cmd) && arm_cmd.response.success) {
            logMessage("UAV0解锁成功");
        } else {
            logMessage("UAV0解锁失败");
            return false;
        }
    }
    
    return true;
}

void DroneControlPanel::sendPositionTarget(double x, double y, double z, double yaw)
{
    mavros_msgs::PositionTarget msg;
    msg.header.stamp = ros::Time::now();
    msg.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    
    // 位置控制
    msg.type_mask = mavros_msgs::PositionTarget::IGNORE_VX |
                    mavros_msgs::PositionTarget::IGNORE_VY |
                    mavros_msgs::PositionTarget::IGNORE_VZ |
                    mavros_msgs::PositionTarget::IGNORE_AFX |
                    mavros_msgs::PositionTarget::IGNORE_AFY |
                    mavros_msgs::PositionTarget::IGNORE_AFZ |
                    mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
    
    msg.position.x = x;
    msg.position.y = y;
    msg.position.z = z;
    msg.yaw = yaw;
    
    uav0_velocity_pub_.publish(msg);
}

void DroneControlPanel::sendVelocityTarget(double vx, double vy, double vz, double yaw_rate)
{
    mavros_msgs::PositionTarget msg;
    msg.header.stamp = ros::Time::now();
    msg.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    
    // 速度控制
    msg.type_mask = mavros_msgs::PositionTarget::IGNORE_PX |
                    mavros_msgs::PositionTarget::IGNORE_PY |
                    mavros_msgs::PositionTarget::IGNORE_PZ |
                    mavros_msgs::PositionTarget::IGNORE_AFX |
                    mavros_msgs::PositionTarget::IGNORE_AFY |
                    mavros_msgs::PositionTarget::IGNORE_AFZ |
                    mavros_msgs::PositionTarget::IGNORE_YAW;
    
    msg.velocity.x = vx;
    msg.velocity.y = vy;
    msg.velocity.z = vz;
    msg.yaw_rate = yaw_rate;
    
    uav0_velocity_pub_.publish(msg);
}

// 修改 calculateVisualInterceptVelocity 函数，处理无效depth的情况
void DroneControlPanel::calculateVisualInterceptVelocity()
{
    // 获取视觉检测数据
    double pixel_error_x = visual_kalman_pose_.orientation.x; // 像素偏差 x
    double pixel_error_y = visual_kalman_pose_.orientation.y; // 像素偏差 y
    double target_depth = visual_kalman_pose_.position.z;     // 目标深度
    
    // 如果深度数据无效，使用默认深度或估算深度
    if (!std::isfinite(target_depth) || target_depth <= 0.001) {
        target_depth = 2.0; // 使用默认距离2米
        logMessage("使用默认深度值: 2.0m");
    }
    
    // 控制参数
    double kp_xy = 0.002;   // 横向比例系数
    double kp_z = 0.5;      // 深度比例系数  
    double kp_yaw = 0.01;   // 偏航比例系数
    double target_distance = 0.5; // 期望跟踪距离
    double max_velocity = 2.0;     // 最大速度限制
    
    // 计算期望速度
    double desired_vx = 0.0; // 前后方向
    double desired_vy = -pixel_error_x * kp_xy; // 左右方向（根据像素偏差）
    double desired_vz = -pixel_error_y * kp_xy; // 上下方向（根据像素偏差）
    double desired_yaw_rate = -pixel_error_x * kp_yaw; // 偏航角速度
    
    // 深度控制 - 保持目标距离
    if (target_depth > 0.1) {
        double depth_error = target_depth - target_distance;
        desired_vx = depth_error * kp_z;
    }
    
    // 速度限制
    desired_vx = std::max(-max_velocity, std::min(max_velocity, desired_vx));
    desired_vy = std::max(-max_velocity, std::min(max_velocity, desired_vy));
    desired_vz = std::max(-max_velocity, std::min(max_velocity, desired_vz));
    desired_yaw_rate = std::max(-1.0, std::min(1.0, desired_yaw_rate));
    
    // 发送速度命令
    sendVelocityTarget(desired_vx, desired_vy, desired_vz, desired_yaw_rate);
    
    // 调试信息
    if (debug_counter_++ % 10 == 0) { // 每500ms打印一次
        logMessage(QString("拦截控制: 像素偏差(%1,%2) 深度%3m 速度(%.2f,%.2f,%.2f) 偏航率%.2f")
            .arg(pixel_error_x).arg(pixel_error_y).arg(target_depth)
            .arg(desired_vx).arg(desired_vy).arg(desired_vz).arg(desired_yaw_rate));
    }
}

void DroneControlPanel::publishControlCommand()
{
    // 只在自动模式下发布命令
    if (intercept_mode_ == MANUAL_CTRL || intercept_mode_ == POSITION_MODE) {
        return;
    }
    
    // 状态机会在各自的处理函数中发布相应的控制命令
}

// ==================== 按钮回调函数 ====================

void DroneControlPanel::onTakeoffClicked()
{
    if (!is_connected_) {
        logMessage("请先连接UAV0");
        return;
    }
    
    if (is_flying_) {
        logMessage("UAV0已经在飞行中");
        return;
    }
    
    takeoff_height_ = takeoff_height_spinbox_->value();
    
    // 获取当前位置作为起飞点
    double current_x = uav0_current_pose_.pose.position.x;
    double current_y = uav0_current_pose_.pose.position.y;
    
    // 设置目标悬停点（在当前位置上方）
    target_hover_position_.x = current_x;
    target_hover_position_.y = current_y; 
    target_hover_position_.z = takeoff_height_;
    target_hover_yaw_ = 0.0; // 朝北
    
    // 直接切换到悬停模式，让状态机处理起飞过程
    intercept_mode_ = HOVER_MODE;
    hover_target_set_ = true;
    
    logMessage(QString("UAV0设置起飞目标点: (%.2f, %.2f, %.2f)")
        .arg(target_hover_position_.x)
        .arg(target_hover_position_.y) 
        .arg(target_hover_position_.z));
    
    updateButtonStates();
}

void DroneControlPanel::onLandClicked()
{
    if (!is_flying_) {
        logMessage("UAV0未在飞行状态");
        return;
    }
    
    mavros_msgs::CommandTOL srv;
    if (uav0_land_client_.call(srv) && srv.response.success) {
        intercept_mode_ = LANDING_MODE;
        logMessage("UAV0开始降落");
    } else {
        logMessage("UAV0降落命令失败");
    }
}

void DroneControlPanel::onHoverModeClicked()
{
    if (!is_connected_) {
        logMessage("请先连接UAV0");
        return;
    }
    
    intercept_mode_ = HOVER_MODE;
    hover_target_set_ = false; // 让系统使用当前位置作为悬停点
    logMessage("切换到悬停模式");
    updateButtonStates();
}

void DroneControlPanel::onInterceptModeClicked()
{
    if (!is_flying_) {
        logMessage("请先起飞");
        return;
    }
    
    if (!visual_target_detected_) {
        logMessage("警告：未检测到视觉目标，但仍启动拦截模式");
    }
    
    intercept_mode_ = INTERCEPT_MODE;
    logMessage("切换到视觉拦截模式");
    updateButtonStates();
}

void DroneControlPanel::onPositionModeClicked()
{
    if (!is_flying_) {
        logMessage("请先起飞");
        return;
    }
    
    // 切换到定点模式（PX4的POSITION模式）
    mavros_msgs::SetMode mode_cmd;
    mode_cmd.request.custom_mode = "POSCTL";
    if (uav0_set_mode_client_.call(mode_cmd) && mode_cmd.response.mode_sent) {
        intercept_mode_ = POSITION_MODE;
        logMessage("切换到定点模式");
    } else {
        logMessage("切换到定点模式失败");
    }
    updateButtonStates();
}

void DroneControlPanel::onEmergencyStopClicked()
{
    intercept_mode_ = EMERGENCY;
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
        logMessage("UAV0上锁成功");
    } else {
        logMessage("UAV0上锁失败");
    }
    updateButtonStates();
}

// ==================== 参数变更回调函数 ====================

void DroneControlPanel::onTakeoffHeightChanged(double height)
{
    takeoff_height_ = height;
    logMessage(QString("起飞高度设置为: %1m").arg(height));
}

void DroneControlPanel::onHoverPositionXChanged(double x)
{
    target_hover_position_.x = x;
    if (intercept_mode_ == HOVER_MODE) {
        hover_target_set_ = true;
        logMessage(QString("悬停X位置更新为: %1m").arg(x));
    }
}

void DroneControlPanel::onHoverPositionYChanged(double y)
{
    target_hover_position_.y = y;
    if (intercept_mode_ == HOVER_MODE) {
        hover_target_set_ = true;
        logMessage(QString("悬停Y位置更新为: %1m").arg(y));
    }
}

void DroneControlPanel::onHoverYawChanged(double yaw)
{
    target_hover_yaw_ = yaw * M_PI / 180.0; // 转换为弧度
    if (intercept_mode_ == HOVER_MODE) {
        hover_target_set_ = true;
        logMessage(QString("悬停偏航角更新为: %1度").arg(yaw));
    }
}

// ==================== ROS回调函数 ====================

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

// 在 DroneControlPanel::visualKalmanCallback 中修改检测逻辑
void DroneControlPanel::visualKalmanCallback(const geometry_msgs::Pose::ConstPtr& msg)
{
    visual_kalman_pose_ = *msg;
    visual_last_detection_time_ = ros::Time::now();
    
    // 改进的数据有效性检查
    bool position_valid = std::isfinite(msg->position.z) && 
                         std::abs(msg->position.z) > 0.1 && 
                         std::abs(msg->position.z) < 20.0;
    
    bool orientation_valid = std::isfinite(msg->orientation.x) && 
                            std::isfinite(msg->orientation.y) &&
                            (std::abs(msg->orientation.x) > 1.0 || std::abs(msg->orientation.y) > 1.0);
    
    // 如果position数据无效但orientation数据有效，仍然认为检测到目标
    if (position_valid || orientation_valid) {
        visual_target_detected_ = true;
        // logMessage(QString("视觉目标检测: pos_valid=%1, ori_valid=%2, depth=%3, pixel_x=%4, pixel_y=%5")
        //     .arg(position_valid).arg(orientation_valid)
        //     .arg(msg->position.z).arg(msg->orientation.x).arg(msg->orientation.y));
    } else {
        visual_target_detected_ = false;
        logMessage("视觉目标数据无效");
    }
}

// ==================== 辅助函数 ====================

void DroneControlPanel::updateButtonStates()
{
    takeoff_button_->setEnabled(is_connected_ && !is_flying_);
    land_button_->setEnabled(is_flying_);
    hover_mode_button_->setEnabled(is_connected_);
    intercept_mode_button_->setEnabled(is_flying_);
    position_mode_button_->setEnabled(is_flying_);
    arm_button_->setEnabled(is_connected_ && !is_armed_);
    disarm_button_->setEnabled(is_connected_ && is_armed_);
    
    // 参数控件的启用状态
    takeoff_height_spinbox_->setEnabled(!is_flying_);
    hover_x_spinbox_->setEnabled(is_connected_);
    hover_y_spinbox_->setEnabled(is_connected_);
    hover_yaw_spinbox_->setEnabled(is_connected_);
}

void DroneControlPanel::updateModeDisplay()
{
    QString mode_text;
    QString style;
    
    switch (intercept_mode_) {
    case MANUAL_CTRL:
        mode_text = "手动控制";
        style = "QLabel { color: blue; font-weight: bold; font-size: 14px; }";
        break;
    case HOVER_MODE:
        mode_text = "悬停模式";
        style = "QLabel { color: green; font-weight: bold; font-size: 14px; }";
        break;
    case INTERCEPT_MODE:
        mode_text = QString("拦截模式 (%1)").arg(visual_target_detected_ ? "目标锁定" : "搜索中");
        style = "QLabel { color: orange; font-weight: bold; font-size: 14px; }";
        break;
    case POSITION_MODE:
        mode_text = "定点模式";
        style = "QLabel { color: purple; font-weight: bold; font-size: 14px; }";
        break;
    case LANDING_MODE:
        mode_text = "降落模式";
        style = "QLabel { color: brown; font-weight: bold; font-size: 14px; }";
        break;
    case EMERGENCY:
        mode_text = "紧急停止";
        style = "QLabel { color: red; font-weight: bold; font-size: 14px; background-color: yellow; }";
        break;
    }
    
    mode_status_label_->setText(mode_text);
    mode_status_label_->setStyleSheet(style);
}

void DroneControlPanel::updateStatus()
{
    // 更新连接状态
    connection_status_label_->setText(is_connected_ ? "已连接" : "未连接");
    setStatusColor(connection_status_label_, is_connected_ ? "green" : "red");
    
    // 更新飞行模式
    flight_mode_label_->setText(current_flight_mode_);
    
    // 更新解锁状态
    armed_status_label_->setText(is_armed_ ? "已解锁" : "已上锁");
    setStatusColor(armed_status_label_, is_armed_ ? "green" : "red");
    
    // 更新高度和位置
    altitude_label_->setText(QString("%1 m").arg(current_altitude_, 0, 'f', 2));
    
    if (uav0_current_pose_.header.stamp.toSec() > 0) {
        position_label_->setText(QString("(%.2f, %.2f, %.2f)")
            .arg(uav0_current_pose_.pose.position.x)
            .arg(uav0_current_pose_.pose.position.y)
            .arg(uav0_current_pose_.pose.position.z));
    }
    
   // 更新视觉状态显示
if (visual_target_detected_) {
    visual_status_label_->setText("目标已锁定");
    setStatusColor(visual_status_label_, "green");
    
    // 使用更安全的字符串格式化方法
    // 显示位置数据
    if (std::isfinite(visual_kalman_pose_.position.x)) {
        QString pos_text = QString("(%1, %2, %3)")
            .arg(visual_kalman_pose_.position.x, 0, 'f', 2)
            .arg(visual_kalman_pose_.position.y, 0, 'f', 2)
            .arg(visual_kalman_pose_.position.z, 0, 'f', 2);
        visual_position_label_->setText(pos_text);
    } else {
        visual_position_label_->setText("位置数据无效");
    }
    
    // 显示像素偏差
    QString pixel_text = QString("(%1, %2)")
        .arg(visual_kalman_pose_.orientation.x, 0, 'f', 0)
        .arg(visual_kalman_pose_.orientation.y, 0, 'f', 0);
    visual_pixel_label_->setText(pixel_text);
    
    // 显示深度
    if (std::isfinite(visual_kalman_pose_.position.z)) {
        QString depth_text = QString("%1 m").arg(visual_kalman_pose_.position.z, 0, 'f', 2);
        visual_depth_label_->setText(depth_text);
    } else {
        visual_depth_label_->setText("深度无效");
    }
    
} else {
    visual_status_label_->setText("搜索中");
    setStatusColor(visual_status_label_, "orange");
    visual_position_label_->setText("--");
    visual_pixel_label_->setText("--");
    visual_depth_label_->setText("--");
}
    
    updateButtonStates();
    updateModeDisplay();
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
    ROS_INFO_STREAM("[DroneControlPanel] " << message.toStdString());
}

void DroneControlPanel::load(const rviz::Config& config)
{
    rviz::Panel::load(config);
    
    float takeoff_height;
    if (config.mapGetFloat("takeoff_height", &takeoff_height)) {
        takeoff_height_spinbox_->setValue(takeoff_height);
    }
    
    float hover_x;
    if (config.mapGetFloat("hover_x", &hover_x)) {
        hover_x_spinbox_->setValue(hover_x);
    }
    
    float hover_y;
    if (config.mapGetFloat("hover_y", &hover_y)) {
        hover_y_spinbox_->setValue(hover_y);
    }
    
    float hover_yaw;
    if (config.mapGetFloat("hover_yaw", &hover_yaw)) {
        hover_yaw_spinbox_->setValue(hover_yaw);
    }
}

void DroneControlPanel::save(rviz::Config config) const
{
    rviz::Panel::save(config);
    config.mapSetValue("takeoff_height", takeoff_height_spinbox_->value());
    config.mapSetValue("hover_x", hover_x_spinbox_->value());
    config.mapSetValue("hover_y", hover_y_spinbox_->value());
    config.mapSetValue("hover_yaw", hover_yaw_spinbox_->value());
}

} // namespace drone_control_rviz_plugin

// 注册插件
PLUGINLIB_EXPORT_CLASS(drone_control_rviz_plugin::DroneControlPanel, rviz::Panel)