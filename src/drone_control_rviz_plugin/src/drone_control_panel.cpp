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
    // 初始化像素控制参数
    , kp_xy_(0.002)
    , kp_z_(0.5)
    , kp_yaw_(0.01)
    , target_distance_(0.5)
    , max_velocity_(2.0)
    , position_velocity_(1.0)
    , pixel_dead_zone_(10.0)
    // 初始化速度增益参数
    , kp_vx_(1.0)
    , kp_vy_(0.8)
    , kp_vz_(0.6)
    , kp_yaw_rate_(0.5)
    // 轨迹显示参数
    , show_trajectory_(true)
    , max_trajectory_points_(1000)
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
    if (trajectory_timer_)
        trajectory_timer_->stop();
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
    
    visual_layout->addWidget(new QLabel("控制方法:"), 4, 0);
    control_method_label_ = new QLabel("--");
    control_method_label_->setStyleSheet("QLabel { color: green; font-weight: bold; }");
    visual_layout->addWidget(control_method_label_, 4, 1);
    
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
    
    // 轨迹控制按钮
    clear_trajectory_button_ = new QPushButton("清除轨迹");
    clear_trajectory_button_->setStyleSheet("QPushButton { background-color: #795548; color: white; font-weight: bold; padding: 8px; }");
    control_layout->addWidget(clear_trajectory_button_, 4, 0);
    
    // 轨迹显示开关
    show_trajectory_checkbox_ = new QCheckBox("显示轨迹");
    show_trajectory_checkbox_->setChecked(true);
    control_layout->addWidget(show_trajectory_checkbox_, 4, 1);
    
    control_group_->setLayout(control_layout);
    
    // 4. 参数设置组
    params_group_ = new QGroupBox("基础控制参数");
    QGridLayout* params_layout = new QGridLayout;
    
    // 起飞高度
    params_layout->addWidget(new QLabel("起飞高度 (m):"), 0, 0);
    takeoff_height_spinbox_ = new QDoubleSpinBox;
    takeoff_height_spinbox_->setRange(0.5, 10.0);
    takeoff_height_spinbox_->setSingleStep(0.1);
    takeoff_height_spinbox_->setValue(2.0);
    takeoff_height_spinbox_->setDecimals(1);
    params_layout->addWidget(takeoff_height_spinbox_, 0, 1);
    
    // 悬停高度
    params_layout->addWidget(new QLabel("悬停高度 (m):"), 1, 0);
    hover_height_spinbox_ = new QDoubleSpinBox;
    hover_height_spinbox_->setRange(0.5, 10.0);
    hover_height_spinbox_->setSingleStep(0.1);
    hover_height_spinbox_->setValue(2.0);
    hover_height_spinbox_->setDecimals(1);
    params_layout->addWidget(hover_height_spinbox_, 1, 1);
    
    // 悬停位置X
    params_layout->addWidget(new QLabel("悬停位置X (m):"), 2, 0);
    hover_x_spinbox_ = new QDoubleSpinBox;
    hover_x_spinbox_->setRange(-100.0, 100.0);
    hover_x_spinbox_->setSingleStep(0.1);
    hover_x_spinbox_->setValue(0.0);
    hover_x_spinbox_->setDecimals(1);
    params_layout->addWidget(hover_x_spinbox_, 2, 1);
    
    // 悬停位置Y
    params_layout->addWidget(new QLabel("悬停位置Y (m):"), 3, 0);
    hover_y_spinbox_ = new QDoubleSpinBox;
    hover_y_spinbox_->setRange(-100.0, 100.0);
    hover_y_spinbox_->setSingleStep(0.1);
    hover_y_spinbox_->setValue(0.0);
    hover_y_spinbox_->setDecimals(1);
    params_layout->addWidget(hover_y_spinbox_, 3, 1);
    
    // 悬停偏航角
    params_layout->addWidget(new QLabel("悬停偏航角 (度):"), 4, 0);
    hover_yaw_spinbox_ = new QDoubleSpinBox;
    hover_yaw_spinbox_->setRange(-180.0, 180.0);
    hover_yaw_spinbox_->setSingleStep(5.0);
    hover_yaw_spinbox_->setValue(0.0);
    hover_yaw_spinbox_->setDecimals(1);
    params_layout->addWidget(hover_yaw_spinbox_, 4, 1);
    
    params_group_->setLayout(params_layout);
    
    // 5. 翻页控制参数组（修改：使用QTabWidget）
    control_params_group_ = new QGroupBox("控制参数");
    QVBoxLayout* control_params_layout = new QVBoxLayout;
    
    control_params_tab_ = new QTabWidget;
    
    // 像素控制参数页面
    pixel_control_page_ = new QWidget;
    QGridLayout* pixel_layout = new QGridLayout;
    
    // 横向比例系数
    pixel_layout->addWidget(new QLabel("横向Kp:"), 0, 0);
    kp_xy_spinbox_ = new QDoubleSpinBox;
    kp_xy_spinbox_->setRange(0.0001, 0.1);
    kp_xy_spinbox_->setSingleStep(0.0001);
    kp_xy_spinbox_->setValue(0.002);
    kp_xy_spinbox_->setDecimals(4);
    pixel_layout->addWidget(kp_xy_spinbox_, 0, 1);
    
    // 深度比例系数
    pixel_layout->addWidget(new QLabel("深度Kp:"), 1, 0);
    kp_z_spinbox_ = new QDoubleSpinBox;
    kp_z_spinbox_->setRange(0.01, 5.0);
    kp_z_spinbox_->setSingleStep(0.01);
    kp_z_spinbox_->setValue(0.5);
    kp_z_spinbox_->setDecimals(2);
    pixel_layout->addWidget(kp_z_spinbox_, 1, 1);
    
    // 偏航比例系数
    pixel_layout->addWidget(new QLabel("偏航Kp:"), 2, 0);
    kp_yaw_spinbox_ = new QDoubleSpinBox;
    kp_yaw_spinbox_->setRange(0.001, 0.1);
    kp_yaw_spinbox_->setSingleStep(0.001);
    kp_yaw_spinbox_->setValue(0.01);
    kp_yaw_spinbox_->setDecimals(3);
    pixel_layout->addWidget(kp_yaw_spinbox_, 2, 1);
    
    // 期望跟踪距离
    pixel_layout->addWidget(new QLabel("跟踪距离 (m):"), 3, 0);
    target_distance_spinbox_ = new QDoubleSpinBox;
    target_distance_spinbox_->setRange(0.1, 5.0);
    target_distance_spinbox_->setSingleStep(0.1);
    target_distance_spinbox_->setValue(0.5);
    target_distance_spinbox_->setDecimals(1);
    pixel_layout->addWidget(target_distance_spinbox_, 3, 1);
    
    // 最大速度限制
    pixel_layout->addWidget(new QLabel("最大速度 (m/s):"), 4, 0);
    max_velocity_spinbox_ = new QDoubleSpinBox;
    max_velocity_spinbox_->setRange(0.1, 10.0);
    max_velocity_spinbox_->setSingleStep(0.1);
    max_velocity_spinbox_->setValue(2.0);
    max_velocity_spinbox_->setDecimals(1);
    pixel_layout->addWidget(max_velocity_spinbox_, 4, 1);
    
    // 位置控制速度
    pixel_layout->addWidget(new QLabel("位置控制速度 (m/s):"), 5, 0);
    position_velocity_spinbox_ = new QDoubleSpinBox;
    position_velocity_spinbox_->setRange(0.1, 5.0);
    position_velocity_spinbox_->setSingleStep(0.1);
    position_velocity_spinbox_->setValue(1.0);
    position_velocity_spinbox_->setDecimals(1);
    pixel_layout->addWidget(position_velocity_spinbox_, 5, 1);
    
    // 像素死区
    pixel_layout->addWidget(new QLabel("像素死区:"), 6, 0);
    pixel_dead_zone_spinbox_ = new QDoubleSpinBox;
    pixel_dead_zone_spinbox_->setRange(0.0, 100.0);
    pixel_dead_zone_spinbox_->setSingleStep(1.0);
    pixel_dead_zone_spinbox_->setValue(10.0);
    pixel_dead_zone_spinbox_->setDecimals(0);
    pixel_layout->addWidget(pixel_dead_zone_spinbox_, 6, 1);
    
    pixel_control_page_->setLayout(pixel_layout);
    
    // 速度增益参数页面
    velocity_gains_page_ = new QWidget;
    QGridLayout* velocity_layout = new QGridLayout;
    
    // X轴速度增益
    velocity_layout->addWidget(new QLabel("X轴速度增益:"), 0, 0);
    kp_vx_spinbox_ = new QDoubleSpinBox;
    kp_vx_spinbox_->setRange(0.1, 5.0);
    kp_vx_spinbox_->setSingleStep(0.1);
    kp_vx_spinbox_->setValue(1.0);
    kp_vx_spinbox_->setDecimals(1);
    velocity_layout->addWidget(kp_vx_spinbox_, 0, 1);
    
    // Y轴速度增益
    velocity_layout->addWidget(new QLabel("Y轴速度增益:"), 1, 0);
    kp_vy_spinbox_ = new QDoubleSpinBox;
    kp_vy_spinbox_->setRange(0.1, 5.0);
    kp_vy_spinbox_->setSingleStep(0.1);
    kp_vy_spinbox_->setValue(0.8);
    kp_vy_spinbox_->setDecimals(1);
    velocity_layout->addWidget(kp_vy_spinbox_, 1, 1);
    
    // Z轴速度增益
    velocity_layout->addWidget(new QLabel("Z轴速度增益:"), 2, 0);
    kp_vz_spinbox_ = new QDoubleSpinBox;
    kp_vz_spinbox_->setRange(0.1, 5.0);
    kp_vz_spinbox_->setSingleStep(0.1);
    kp_vz_spinbox_->setValue(0.6);
    kp_vz_spinbox_->setDecimals(1);
    velocity_layout->addWidget(kp_vz_spinbox_, 2, 1);
    
    // 偏航角速度增益
    velocity_layout->addWidget(new QLabel("偏航角速度增益:"), 3, 0);
    kp_yaw_rate_spinbox_ = new QDoubleSpinBox;
    kp_yaw_rate_spinbox_->setRange(0.1, 5.0);
    kp_yaw_rate_spinbox_->setSingleStep(0.1);
    kp_yaw_rate_spinbox_->setValue(0.5);
    kp_yaw_rate_spinbox_->setDecimals(1);
    velocity_layout->addWidget(kp_yaw_rate_spinbox_, 3, 1);
    
    // 复制的参数（新增）
    // 最大速度限制（复制）
    velocity_layout->addWidget(new QLabel("最大速度 (m/s):"), 4, 0);
    vel_gain_max_velocity_spinbox_ = new QDoubleSpinBox;
    vel_gain_max_velocity_spinbox_->setRange(0.1, 10.0);
    vel_gain_max_velocity_spinbox_->setSingleStep(0.1);
    vel_gain_max_velocity_spinbox_->setValue(2.0);
    vel_gain_max_velocity_spinbox_->setDecimals(1);
    velocity_layout->addWidget(vel_gain_max_velocity_spinbox_, 4, 1);
    
    // 位置控制速度（复制）
    velocity_layout->addWidget(new QLabel("位置控制速度 (m/s):"), 5, 0);
    vel_gain_position_velocity_spinbox_ = new QDoubleSpinBox;
    vel_gain_position_velocity_spinbox_->setRange(0.1, 5.0);
    vel_gain_position_velocity_spinbox_->setSingleStep(0.1);
    vel_gain_position_velocity_spinbox_->setValue(1.0);
    vel_gain_position_velocity_spinbox_->setDecimals(1);
    velocity_layout->addWidget(vel_gain_position_velocity_spinbox_, 5, 1);
    
    // 跟踪距离（复制）
    velocity_layout->addWidget(new QLabel("跟踪距离 (m):"), 6, 0);
    vel_gain_target_distance_spinbox_ = new QDoubleSpinBox;
    vel_gain_target_distance_spinbox_->setRange(0.1, 5.0);
    vel_gain_target_distance_spinbox_->setSingleStep(0.1);
    vel_gain_target_distance_spinbox_->setValue(0.5);
    vel_gain_target_distance_spinbox_->setDecimals(1);
    velocity_layout->addWidget(vel_gain_target_distance_spinbox_, 6, 1);
    
    velocity_gains_page_->setLayout(velocity_layout);
    
    // 添加页面到标签控件
    control_params_tab_->addTab(pixel_control_page_, "像素控制参数");
    control_params_tab_->addTab(velocity_gains_page_, "速度增益参数");
    
    control_params_layout->addWidget(control_params_tab_);
    control_params_group_->setLayout(control_params_layout);
    
    // 6. 日志显示组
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
    main_layout_->addWidget(control_params_group_);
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
    
    // 轨迹可视化发布者
    uav0_trajectory_pub_ = nh_.advertise<visualization_msgs::Marker>("/uav0_trajectory_marker", 10);
    
    // 状态更新定时器
    status_timer_ = new QTimer(this);
    connect(status_timer_, &QTimer::timeout, this, &DroneControlPanel::updateStatus);
    status_timer_->start(100); // 10Hz更新
    
    // 控制指令发布定时器
    control_timer_ = new QTimer(this);
    connect(control_timer_, &QTimer::timeout, this, &DroneControlPanel::publishControlCommand);
    control_timer_->start(50); // 20Hz控制更新
    
    // 轨迹更新定时器
    trajectory_timer_ = new QTimer(this);
    connect(trajectory_timer_, &QTimer::timeout, this, &DroneControlPanel::updateTrajectory);
    trajectory_timer_->start(200); // 5Hz轨迹更新
    
    // 初始化状态
    intercept_mode_ = MANUAL_CTRL;
    hover_target_set_ = false;
    visual_target_detected_ = false;
    target_hover_position_ = geometry_msgs::Point();
    target_hover_yaw_ = 0.0;
    
    // 初始化轨迹
    uav0_trajectory_points_.clear();
    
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
    
    // 轨迹控制连接
    connect(clear_trajectory_button_, &QPushButton::clicked, this, &DroneControlPanel::onClearTrajectoryClicked);
    connect(show_trajectory_checkbox_, &QCheckBox::toggled, this, &DroneControlPanel::onShowTrajectoryToggled);
    
    // 基础参数连接
    connect(takeoff_height_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onTakeoffHeightChanged);
    connect(hover_height_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onHoverHeightChanged);
    connect(hover_x_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onHoverPositionXChanged);
    connect(hover_y_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onHoverPositionYChanged);
    connect(hover_yaw_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onHoverYawChanged);
    
    // 像素控制参数连接
    connect(kp_xy_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onKpXyChanged);
    connect(kp_z_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onKpZChanged);
    connect(kp_yaw_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onKpYawChanged);
    connect(target_distance_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onTargetDistanceChanged);
    connect(max_velocity_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onMaxVelocityChanged);
    connect(position_velocity_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onPositionVelocityChanged);
    connect(pixel_dead_zone_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onPixelDeadZoneChanged);
    
    // 速度增益参数连接
    connect(kp_vx_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onKpVxChanged);
    connect(kp_vy_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onKpVyChanged);
    connect(kp_vz_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onKpVzChanged);
    connect(kp_yaw_rate_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onKpYawRateChanged);
    
    // 速度增益页面的复制参数连接（新增）
    connect(vel_gain_max_velocity_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onVelGainMaxVelocityChanged);
    connect(vel_gain_position_velocity_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onVelGainPositionVelocityChanged);
    connect(vel_gain_target_distance_spinbox_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &DroneControlPanel::onVelGainTargetDistanceChanged);
}

// ==================== 参数同步函数（新增） ====================

void DroneControlPanel::syncParameterValues()
{
    // 同步复制的参数值，防止不一致
    vel_gain_max_velocity_spinbox_->setValue(max_velocity_);
    vel_gain_position_velocity_spinbox_->setValue(position_velocity_);
    vel_gain_target_distance_spinbox_->setValue(target_distance_);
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
        target_hover_position_.z = hover_height_spinbox_->value();
        target_hover_yaw_ = 0.0;
        hover_target_set_ = true;
        logMessage("设置当前位置为悬停目标");
    } else {
        // 动态更新悬停高度
        target_hover_position_.z = hover_height_spinbox_->value();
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
    
    // 基于视觉的拦截控制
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
    msg.coordinate_frame = mavros_msgs::PositionTarget::FRAME_BODY_NED;  // 修改：使用机体坐标系
    
    // 速度控制
    msg.type_mask = mavros_msgs::PositionTarget::IGNORE_PX |
                    mavros_msgs::PositionTarget::IGNORE_PY |
                    mavros_msgs::PositionTarget::IGNORE_PZ |
                    mavros_msgs::PositionTarget::IGNORE_AFX |
                    mavros_msgs::PositionTarget::IGNORE_AFY |
                    mavros_msgs::PositionTarget::IGNORE_AFZ |
                    mavros_msgs::PositionTarget::IGNORE_YAW;
    
    msg.velocity.x = vx;  // 前进/后退 (机体X轴)
    msg.velocity.y = vy;  // 左/右 (机体Y轴)  
    msg.velocity.z = vz;  // 上/下 (机体Z轴)
    msg.yaw_rate = yaw_rate;  // 偏航角速度
    
    uav0_velocity_pub_.publish(msg);
}


void DroneControlPanel::calculateVisualInterceptVelocity()
{
    // 从界面获取最新的控制参数
    double kp_xy = kp_xy_;
    double kp_z = kp_z_;
    double target_distance = target_distance_;
    double max_velocity = max_velocity_;
    double position_velocity = position_velocity_;
    
    // 获取速度增益参数
    double kp_vx = kp_vx_;
    double kp_vy = kp_vy_;
    double kp_vz = kp_vz_;
    double kp_yaw_rate = kp_yaw_rate_;
    
    // 获取视觉检测数据
    double pixel_error_x = visual_kalman_pose_.orientation.x;  // 像素偏差 x (水平)
    double pixel_error_y = visual_kalman_pose_.orientation.y;  // 像素偏差 y (垂直)
    double target_depth = visual_kalman_pose_.position.z;      // 目标深度
    double relative_x = visual_kalman_pose_.position.x;        // 相对位置 x (水平)
    double relative_y = visual_kalman_pose_.position.y;        // 相对位置 y (垂直)
    
    // 初始化期望速度 (机体坐标系)
    double desired_vx = 0.0;  // 前进/后退
    double desired_vy = 0.0;  // 左/右
    double desired_vz = 0.0;  // 上/下
    double desired_yaw_rate = 0.0;  // 偏航角速度
    
    QString control_method = "悬停";
    
    // 优先级1：使用相对位置向量控制（当位置数据有效时）
    bool position_valid = std::isfinite(relative_x) && std::isfinite(relative_y) && std::isfinite(target_depth) &&
                         (std::abs(relative_x) > 0.01 || std::abs(relative_y) > 0.01 || std::abs(target_depth) > 0.1);
    
    if (position_valid) {
        control_method = "位置向量控制+偏航";
        
        // 在机体坐标系下进行控制
        // 注意：这里假设视觉检测的相对位置已经是相对于机体坐标系的
        
        // 前进/后退控制 (X轴 - 接近目标)
        if (std::abs(target_depth) > target_distance) {
            double depth_error = target_depth - target_distance;
            desired_vx = depth_error * kp_z * kp_vx;
        }
        
        // 左右控制 (Y轴 - 水平跟踪)
        if (std::abs(relative_x) > 0.05) {  // 死区
            desired_vy = -relative_x * position_velocity * kp_xy * kp_vy;
        }
        
        // 上下控制 (Z轴 - 垂直跟踪) 
        if (std::abs(relative_y) > 0.05) {  // 死区
            desired_vz = -relative_y * position_velocity * kp_z * kp_vz;
        }
        
        // 偏航控制：使用横轴误差作为角速度环输入
        if (std::isfinite(pixel_error_x) && std::abs(pixel_error_x) > 5.0) {  // 像素死区
            desired_yaw_rate = -pixel_error_x * kp_yaw_rate * 0.01;
        }
    }
    // 优先级2：使用像素偏差控制（当没有位置数据但有像素数据时）
    else if (std::isfinite(pixel_error_x) && std::isfinite(pixel_error_y) &&
            (std::abs(pixel_error_x) > 5.0 || std::abs(pixel_error_y) > 5.0)) {
        
        control_method = "像素偏差控制";
        
        // 前进速度（保持一定的接近速度）
        if (std::isfinite(target_depth) && target_depth > target_distance) {
            desired_vx = (target_depth - target_distance) * kp_z * kp_vx;
        } else {
            desired_vx = 0.2 * kp_vx;  // 缓慢接近
        }
        
        // 左右控制（机体Y轴）
        desired_vy = -pixel_error_x * kp_xy * kp_vy;
        
        // 上下控制（机体Z轴）
        desired_vz = -pixel_error_y * kp_xy * kp_vz;
        
        // 偏航控制
        desired_yaw_rate = -pixel_error_x * kp_yaw_rate * 0.005;
    }
    // 优先级3：没有有效数据时保持悬停
    else {
        control_method = "保持悬停";
        desired_vx = 0.0;
        desired_vy = 0.0; 
        desired_vz = 0.0;
        desired_yaw_rate = 0.0;
    }
    
    // 速度限制
    desired_vx = std::max(-max_velocity, std::min(max_velocity, desired_vx));
    desired_vy = std::max(-max_velocity, std::min(max_velocity, desired_vy));
    desired_vz = std::max(-max_velocity, std::min(max_velocity, desired_vz));
    desired_yaw_rate = std::max(-2.0, std::min(2.0, desired_yaw_rate));
    
    // 发送速度命令（机体坐标系）
    sendVelocityTarget(desired_vx, desired_vy, desired_vz, desired_yaw_rate);
    
    // 更新控制方法显示
    control_method_label_->setText(control_method);
    
    // 调试信息
    if (debug_counter_++ % 10 == 0) {
        QString debug_msg = QString("拦截控制[%1]: 像素偏差(%2,%3) 深度%4m 相对位置(%5,%6) 机体速度(%7,%8,%9) 偏航率%10")
            .arg(control_method)
            .arg(pixel_error_x, 0, 'f', 1)
            .arg(pixel_error_y, 0, 'f', 1)
            .arg(target_depth, 0, 'f', 2)
            .arg(relative_x, 0, 'f', 2)
            .arg(relative_y, 0, 'f', 2)
            .arg(desired_vx, 0, 'f', 2)
            .arg(desired_vy, 0, 'f', 2)
            .arg(desired_vz, 0, 'f', 2)
            .arg(desired_yaw_rate, 0, 'f', 2);
        logMessage(debug_msg);
    }
}

void DroneControlPanel::publishControlCommand()
{
    // 只在自动模式下发布命令
    if (intercept_mode_ == MANUAL_CTRL || intercept_mode_ == POSITION_MODE) {
        return;
    }
}

// ==================== 轨迹显示函数 ====================

void DroneControlPanel::updateTrajectory()
{
    if (!show_trajectory_ || !is_connected_) {
        return;
    }
    
    // 添加当前位置到轨迹
    if (uav0_current_pose_.header.stamp.toSec() > 0) {
        geometry_msgs::Point current_point;
        current_point.x = uav0_current_pose_.pose.position.x;
        current_point.y = uav0_current_pose_.pose.position.y;
        current_point.z = uav0_current_pose_.pose.position.z;
        
        // 如果轨迹为空或者与最后一个点距离足够大，则添加新点
        if (uav0_trajectory_points_.empty() || 
            std::sqrt(std::pow(current_point.x - uav0_trajectory_points_.back().x, 2) +
                     std::pow(current_point.y - uav0_trajectory_points_.back().y, 2) +
                     std::pow(current_point.z - uav0_trajectory_points_.back().z, 2)) > 0.1) {
            uav0_trajectory_points_.push_back(current_point);
            
            // 限制轨迹点数量
            if (uav0_trajectory_points_.size() > max_trajectory_points_) {
                uav0_trajectory_points_.erase(uav0_trajectory_points_.begin());
            }
        }
    }
    
    // 发布轨迹可视化
    publishTrajectoryMarker();
}

void DroneControlPanel::publishTrajectoryMarker()
{
    visualization_msgs::Marker trajectory_marker;
    trajectory_marker.header.frame_id = "map";
    trajectory_marker.header.stamp = ros::Time::now();
    trajectory_marker.ns = "uav0_trajectory";
    trajectory_marker.id = 0;
    trajectory_marker.type = visualization_msgs::Marker::LINE_STRIP;
    trajectory_marker.action = visualization_msgs::Marker::ADD;
    
    // 设置线条属性
    trajectory_marker.scale.x = 0.05;
    trajectory_marker.color.a = 0.8;
    trajectory_marker.color.r = 1.0;
    trajectory_marker.color.g = 0.0;
    trajectory_marker.color.b = 0.0;
    
    // 设置轨迹点
    trajectory_marker.points = uav0_trajectory_points_;
    
    uav0_trajectory_pub_.publish(trajectory_marker);
}

void DroneControlPanel::clearTrajectory()
{
    uav0_trajectory_points_.clear();
    
    // 发布空的轨迹marker来清除显示
    visualization_msgs::Marker clear_marker;
    clear_marker.header.frame_id = "map";
    clear_marker.header.stamp = ros::Time::now();
    clear_marker.ns = "uav0_trajectory";
    clear_marker.id = 0;
    clear_marker.action = visualization_msgs::Marker::DELETE;
    
    uav0_trajectory_pub_.publish(clear_marker);
    
    logMessage("UAV0轨迹已清除");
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
    target_hover_yaw_ = 0.0;
    
    // 同步悬停高度spinbox的值
    hover_height_spinbox_->setValue(takeoff_height_);
    
    // 直接切换到悬停模式
    intercept_mode_ = HOVER_MODE;
    hover_target_set_ = true;
    
    logMessage(QString("UAV0设置起飞目标点: (%1, %2, %3)")
        .arg(target_hover_position_.x, 0, 'f', 2)
        .arg(target_hover_position_.y, 0, 'f', 2)
        .arg(target_hover_position_.z, 0, 'f', 2));
    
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
    hover_target_set_ = false;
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
    
    // 切换到定点模式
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

void DroneControlPanel::onClearTrajectoryClicked()
{
    clearTrajectory();
}

void DroneControlPanel::onShowTrajectoryToggled(bool checked)
{
    show_trajectory_ = checked;
    if (!checked) {
        clearTrajectory();
    }
    logMessage(QString("轨迹显示: %1").arg(checked ? "开启" : "关闭"));
}

// ==================== 参数变更回调函数 ====================

void DroneControlPanel::onTakeoffHeightChanged(double height)
{
    takeoff_height_ = height;
    logMessage(QString("起飞高度设置为: %1m").arg(height));
}

void DroneControlPanel::onHoverHeightChanged(double height)
{
    if (intercept_mode_ == HOVER_MODE) {
        target_hover_position_.z = height;
        logMessage(QString("悬停高度更新为: %1m").arg(height));
    }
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
    target_hover_yaw_ = yaw * M_PI / 180.0;
    if (intercept_mode_ == HOVER_MODE) {
        hover_target_set_ = true;
        logMessage(QString("悬停偏航角更新为: %1度").arg(yaw));
    }
}

// 像素控制参数回调函数
void DroneControlPanel::onKpXyChanged(double kp)
{
    kp_xy_ = kp;
    logMessage(QString("横向Kp更新为: %1").arg(kp));
}

void DroneControlPanel::onKpZChanged(double kp)
{
    kp_z_ = kp;
    logMessage(QString("深度Kp更新为: %1").arg(kp));
}

void DroneControlPanel::onKpYawChanged(double kp)
{
    kp_yaw_ = kp;
    logMessage(QString("偏航Kp更新为: %1").arg(kp));
}

void DroneControlPanel::onTargetDistanceChanged(double distance)
{
    target_distance_ = distance;
    // 同步速度增益页面的值
    vel_gain_target_distance_spinbox_->blockSignals(true);
    vel_gain_target_distance_spinbox_->setValue(distance);
    vel_gain_target_distance_spinbox_->blockSignals(false);
    logMessage(QString("跟踪距离更新为: %1m").arg(distance));
}

void DroneControlPanel::onMaxVelocityChanged(double velocity)
{
    max_velocity_ = velocity;
    // 同步速度增益页面的值
    vel_gain_max_velocity_spinbox_->blockSignals(true);
    vel_gain_max_velocity_spinbox_->setValue(velocity);
    vel_gain_max_velocity_spinbox_->blockSignals(false);
    logMessage(QString("最大速度更新为: %1m/s").arg(velocity));
}

void DroneControlPanel::onPositionVelocityChanged(double velocity)
{
    position_velocity_ = velocity;
    // 同步速度增益页面的值
    vel_gain_position_velocity_spinbox_->blockSignals(true);
    vel_gain_position_velocity_spinbox_->setValue(velocity);
    vel_gain_position_velocity_spinbox_->blockSignals(false);
    logMessage(QString("位置控制速度更新为: %1m/s").arg(velocity));
}

void DroneControlPanel::onPixelDeadZoneChanged(double zone)
{
    pixel_dead_zone_ = zone;
    logMessage(QString("像素死区更新为: %1").arg(zone));
}

// 速度增益参数回调函数
void DroneControlPanel::onKpVxChanged(double kp)
{
    kp_vx_ = kp;
    logMessage(QString("X轴速度增益更新为: %1").arg(kp));
}

void DroneControlPanel::onKpVyChanged(double kp)
{
    kp_vy_ = kp;
    logMessage(QString("Y轴速度增益更新为: %1").arg(kp));
}

void DroneControlPanel::onKpVzChanged(double kp)
{
    kp_vz_ = kp;
    logMessage(QString("Z轴速度增益更新为: %1").arg(kp));
}

void DroneControlPanel::onKpYawRateChanged(double kp)
{
    kp_yaw_rate_ = kp;
    logMessage(QString("偏航角速度增益更新为: %1").arg(kp));
}

// 速度增益页面的复制参数回调函数（新增）
void DroneControlPanel::onVelGainMaxVelocityChanged(double velocity)
{
    max_velocity_ = velocity;
    // 同步像素控制页面的值
    max_velocity_spinbox_->blockSignals(true);
    max_velocity_spinbox_->setValue(velocity);
    max_velocity_spinbox_->blockSignals(false);
    logMessage(QString("[速度增益页] 最大速度更新为: %1m/s").arg(velocity));
}

void DroneControlPanel::onVelGainPositionVelocityChanged(double velocity)
{
    position_velocity_ = velocity;
    // 同步像素控制页面的值
    position_velocity_spinbox_->blockSignals(true);
    position_velocity_spinbox_->setValue(velocity);
    position_velocity_spinbox_->blockSignals(false);
    logMessage(QString("[速度增益页] 位置控制速度更新为: %1m/s").arg(velocity));
}

void DroneControlPanel::onVelGainTargetDistanceChanged(double distance)
{
    target_distance_ = distance;
    // 同步像素控制页面的值
    target_distance_spinbox_->blockSignals(true);
    target_distance_spinbox_->setValue(distance);
    target_distance_spinbox_->blockSignals(false);
    logMessage(QString("[速度增益页] 跟踪距离更新为: %1m").arg(distance));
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

void DroneControlPanel::visualKalmanCallback(const geometry_msgs::Pose::ConstPtr& msg)
{
    visual_kalman_pose_ = *msg;
    visual_last_detection_time_ = ros::Time::now();
    
    // 数据有效性检查
    bool position_valid = std::isfinite(msg->position.x) && std::isfinite(msg->position.y) && 
                         std::isfinite(msg->position.z) && 
                         (std::abs(msg->position.x) > 0.01 || std::abs(msg->position.y) > 0.01 || std::abs(msg->position.z) > 0.1);
    
    bool orientation_valid = std::isfinite(msg->orientation.x) && 
                            std::isfinite(msg->orientation.y) &&
                            (std::abs(msg->orientation.x) > 1.0 || std::abs(msg->orientation.y) > 1.0);
    
    if (position_valid || orientation_valid) {
        visual_target_detected_ = true;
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
    
    // 轨迹控制按钮
    clear_trajectory_button_->setEnabled(is_connected_);
    show_trajectory_checkbox_->setEnabled(true);
    
    // 参数控件的启用状态
    takeoff_height_spinbox_->setEnabled(!is_flying_);
    hover_height_spinbox_->setEnabled(is_connected_);
    hover_x_spinbox_->setEnabled(is_connected_);
    hover_y_spinbox_->setEnabled(is_connected_);
    hover_yaw_spinbox_->setEnabled(is_connected_);
    
    // 所有控制参数始终可调
    control_params_tab_->setEnabled(true);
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
        position_label_->setText(QString("(%1, %2, %3)")
            .arg(uav0_current_pose_.pose.position.x, 0, 'f', 2)
            .arg(uav0_current_pose_.pose.position.y, 0, 'f', 2)
            .arg(uav0_current_pose_.pose.position.z, 0, 'f', 2));
    } else {
        position_label_->setText("等待位置数据...");
    }
    
    // 更新视觉状态显示
    if (visual_target_detected_) {
        visual_status_label_->setText("目标已锁定");
        setStatusColor(visual_status_label_, "green");
        
        if (std::isfinite(visual_kalman_pose_.position.x)) {
            QString pos_text = QString("(%1, %2, %3)")
                .arg(visual_kalman_pose_.position.x, 0, 'f', 2)
                .arg(visual_kalman_pose_.position.y, 0, 'f', 2)
                .arg(visual_kalman_pose_.position.z, 0, 'f', 2);
            visual_position_label_->setText(pos_text);
        } else {
            visual_position_label_->setText("位置数据无效");
        }
        
        QString pixel_text = QString("(%1, %2)")
            .arg(visual_kalman_pose_.orientation.x, 0, 'f', 0)
            .arg(visual_kalman_pose_.orientation.y, 0, 'f', 0);
        visual_pixel_label_->setText(pixel_text);
        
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
        control_method_label_->setText("--");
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
    
    float value;
    
    // 加载基础参数
    if (config.mapGetFloat("takeoff_height", &value)) {
        takeoff_height_spinbox_->setValue(value);
    }
    if (config.mapGetFloat("hover_height", &value)) {
        hover_height_spinbox_->setValue(value);
    }
    if (config.mapGetFloat("hover_x", &value)) {
        hover_x_spinbox_->setValue(value);
    }
    if (config.mapGetFloat("hover_y", &value)) {
        hover_y_spinbox_->setValue(value);
    }
    if (config.mapGetFloat("hover_yaw", &value)) {
        hover_yaw_spinbox_->setValue(value);
    }
    
    // 加载像素控制参数
    if (config.mapGetFloat("kp_xy", &value)) {
        kp_xy_spinbox_->setValue(value);
    }
    if (config.mapGetFloat("kp_z", &value)) {
        kp_z_spinbox_->setValue(value);
    }
    if (config.mapGetFloat("kp_yaw", &value)) {
        kp_yaw_spinbox_->setValue(value);
    }
    if (config.mapGetFloat("target_distance", &value)) {
        target_distance_spinbox_->setValue(value);
        vel_gain_target_distance_spinbox_->setValue(value);
    }
    if (config.mapGetFloat("max_velocity", &value)) {
        max_velocity_spinbox_->setValue(value);
        vel_gain_max_velocity_spinbox_->setValue(value);
    }
    if (config.mapGetFloat("position_velocity", &value)) {
        position_velocity_spinbox_->setValue(value);
        vel_gain_position_velocity_spinbox_->setValue(value);
    }
    if (config.mapGetFloat("pixel_dead_zone", &value)) {
        pixel_dead_zone_spinbox_->setValue(value);
    }
    
    // 加载速度增益参数
    if (config.mapGetFloat("kp_vx", &value)) {
        kp_vx_spinbox_->setValue(value);
    }
    if (config.mapGetFloat("kp_vy", &value)) {
        kp_vy_spinbox_->setValue(value);
    }
    if (config.mapGetFloat("kp_vz", &value)) {
        kp_vz_spinbox_->setValue(value);
    }
    if (config.mapGetFloat("kp_yaw_rate", &value)) {
        kp_yaw_rate_spinbox_->setValue(value);
    }
    
    // 加载轨迹显示设置
    bool show_trajectory;
    if (config.mapGetBool("show_trajectory", &show_trajectory)) {
        show_trajectory_checkbox_->setChecked(show_trajectory);
    }
}

void DroneControlPanel::save(rviz::Config config) const
{
    rviz::Panel::save(config);
    
    // 保存基础参数
    config.mapSetValue("takeoff_height", takeoff_height_spinbox_->value());
    config.mapSetValue("hover_height", hover_height_spinbox_->value());
    config.mapSetValue("hover_x", hover_x_spinbox_->value());
    config.mapSetValue("hover_y", hover_y_spinbox_->value());
    config.mapSetValue("hover_yaw", hover_yaw_spinbox_->value());
    
    // 保存像素控制参数
    config.mapSetValue("kp_xy", kp_xy_spinbox_->value());
    config.mapSetValue("kp_z", kp_z_spinbox_->value());
    config.mapSetValue("kp_yaw", kp_yaw_spinbox_->value());
    config.mapSetValue("target_distance", target_distance_spinbox_->value());
    config.mapSetValue("max_velocity", max_velocity_spinbox_->value());
    config.mapSetValue("position_velocity", position_velocity_spinbox_->value());
    config.mapSetValue("pixel_dead_zone", pixel_dead_zone_spinbox_->value());
    
    // 保存速度增益参数
    config.mapSetValue("kp_vx", kp_vx_spinbox_->value());
    config.mapSetValue("kp_vy", kp_vy_spinbox_->value());
    config.mapSetValue("kp_vz", kp_vz_spinbox_->value());
    config.mapSetValue("kp_yaw_rate", kp_yaw_rate_spinbox_->value());
    
    // 保存轨迹显示设置
    config.mapSetValue("show_trajectory", show_trajectory_checkbox_->isChecked());
}

} // namespace drone_control_rviz_plugin

// 注册插件
PLUGINLIB_EXPORT_CLASS(drone_control_rviz_plugin::DroneControlPanel, rviz::Panel)