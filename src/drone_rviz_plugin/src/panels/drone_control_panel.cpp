#include "drone_control_panel.h"
#include <pluginlib/class_list_macros.h>
#include <QMessageBox>
#include <algorithm>

namespace drone_rviz_plugin
{

DroneControlPanel::DroneControlPanel(QWidget* parent)
    : rviz::Panel(parent), uav1_namespace_("uav1")  // 设置为UAV1
{
    setup_ui();
    setup_ros();

    // 状态刷新 10 Hz
    update_timer_ = new QTimer(this);
    connect(update_timer_, SIGNAL(timeout()), this, SLOT(update_status()));
    update_timer_->start(100);

    // 指令发布 20 Hz
    setpoint_timer_ = new QTimer(this);
    connect(setpoint_timer_, SIGNAL(timeout()), this, SLOT(publish_setpoint_tick()));
    setpoint_timer_->start(50);

    // 延迟通知定时器 1 Hz
    notification_timer_ = new QTimer(this);
    connect(notification_timer_, SIGNAL(timeout()), this, SLOT(handle_pending_notifications()));
    notification_timer_->start(100);  // 100ms检查一次
}

DroneControlPanel::~DroneControlPanel() = default;

void DroneControlPanel::setup_ui()
{
    QVBoxLayout* main_layout = new QVBoxLayout;

    // ===== 状态显示组 =====
    QGroupBox* status_group = new QGroupBox("无人机状态");
    QVBoxLayout* status_layout = new QVBoxLayout;

    connection_status_ = new QLabel("连接状态: 未连接");
    flight_mode_ = new QLabel("飞行模式: 未知");
    armed_status_ = new QLabel("解锁状态: 未解锁");
    ekf_status_label_ = new QLabel("EKF状态: 未知");
    pose_timestamp_label_ = new QLabel("位置数据: 无");

    battery_bar_ = new QProgressBar();
    battery_bar_->setRange(0, 100);
    QLabel* battery_label = new QLabel("电池电量:");

    altitude_label_ = new QLabel("高度: 0.00 m");
    position_label_ = new QLabel("位置: (0.00, 0.00, 0.00)");

    status_layout->addWidget(connection_status_);
    status_layout->addWidget(flight_mode_);
    status_layout->addWidget(armed_status_);
    status_layout->addWidget(ekf_status_label_);
    status_layout->addWidget(pose_timestamp_label_);
    status_layout->addWidget(battery_label);
    status_layout->addWidget(battery_bar_);
    status_layout->addWidget(altitude_label_);
    status_layout->addWidget(position_label_);
    status_group->setLayout(status_layout);

    // ===== 基础控制组 =====
    QGroupBox* control_group = new QGroupBox("飞行控制");
    QVBoxLayout* control_layout = new QVBoxLayout;

    // 仿真控制行
    QHBoxLayout* sim_layout = new QHBoxLayout;
    reset_world_button_ = new QPushButton("复位仿真世界");
    reset_ekf_button_ = new QPushButton("重置EKF原点");
    clear_trajectory_button_ = new QPushButton("清空轨迹");  // 新增轨迹清空按钮    

    reset_world_button_->setStyleSheet("QPushButton { background-color: #ff6b6b; color: white; font-weight: bold; }");
    reset_ekf_button_->setStyleSheet("QPushButton { background-color: #4ecdc4; color: white; font-weight: bold; }");
    clear_trajectory_button_->setStyleSheet("QPushButton { background-color: #845ef7; color: white; font-weight: bold; }");

    sim_layout->addWidget(reset_world_button_);
    sim_layout->addWidget(reset_ekf_button_);
    sim_layout->addWidget(clear_trajectory_button_);


    QHBoxLayout* arm_layout = new QHBoxLayout;
    arm_button_ = new QPushButton("解锁");
    disarm_button_ = new QPushButton("锁定");
    arm_button_->setStyleSheet("QPushButton { background-color: #51cf66; color: white; font-weight: bold; }");
    disarm_button_->setStyleSheet("QPushButton { background-color: #ff8787; color: white; font-weight: bold; }");
    arm_layout->addWidget(arm_button_);
    arm_layout->addWidget(disarm_button_);

    QHBoxLayout* basic_takeoff_layout = new QHBoxLayout;
    QLabel* altitude_label = new QLabel("起飞高度(m):");
    takeoff_altitude_ = new QLineEdit("2.0");
    takeoff_altitude_->setMaximumWidth(60);
    takeoff_button_ = new QPushButton("起飞");
    basic_takeoff_layout->addWidget(altitude_label);
    basic_takeoff_layout->addWidget(takeoff_altitude_);
    basic_takeoff_layout->addWidget(takeoff_button_);

    land_button_ = new QPushButton("降落");
    offboard_button_ = new QPushButton("OFFBOARD模式");
    mission_button_ = new QPushButton("任务模式");

    control_layout->addLayout(sim_layout);
    control_layout->addLayout(arm_layout);
    control_layout->addLayout(basic_takeoff_layout);
    control_layout->addWidget(land_button_);
    control_layout->addWidget(offboard_button_);
    control_layout->addWidget(mission_button_);
    control_group->setLayout(control_layout);

    // ===== 翻页控制组 =====
    tab_widget_ = new QTabWidget();
    
    // 第一页：规格控制 + 飞往固定点
    QWidget* navigation_page = new QWidget();
    QVBoxLayout* nav_layout = new QVBoxLayout();
    
    // ===== 飞行规格/限制 =====
    QGroupBox* spec_group = new QGroupBox("飞行规格 / 限制");
    QGridLayout* spec_layout = new QGridLayout;
    spec_cruise_xy_speed_ = new QLineEdit("2.0"); // m/s
    spec_cruise_z_speed_  = new QLineEdit("1.0"); // m/s
    spec_yaw_rate_        = new QLineEdit("30.0"); // °/s (信息展示)
    spec_pos_tolerance_   = new QLineEdit("0.20"); // m
    spec_timeout_s_       = new QLineEdit("60");   // s

    spec_layout->addWidget(new QLabel("巡航水平速度(m/s)"), 0, 0);
    spec_layout->addWidget(spec_cruise_xy_speed_, 0, 1);
    spec_layout->addWidget(new QLabel("升降速度(m/s)"), 0, 2);
    spec_layout->addWidget(spec_cruise_z_speed_, 0, 3);
    spec_layout->addWidget(new QLabel("偏航速率(°/s)"), 1, 0);
    spec_layout->addWidget(spec_yaw_rate_, 1, 1);
    spec_layout->addWidget(new QLabel("位置误差容差(m)"), 1, 2);
    spec_layout->addWidget(spec_pos_tolerance_, 1, 3);
    spec_layout->addWidget(new QLabel("超时(s)"), 2, 0);
    spec_layout->addWidget(spec_timeout_s_, 2, 1);
    spec_group->setLayout(spec_layout);

    // ===== 飞往固定点 =====
    QGroupBox* goto_group = new QGroupBox("飞往固定点 (ENU, 本地坐标)");
    QGridLayout* goto_layout = new QGridLayout;
    goal_x_ = new QLineEdit("0.0");
    goal_y_ = new QLineEdit("0.0");
    goal_z_ = new QLineEdit("2.0");
    goal_yaw_deg_ = new QLineEdit("0.0");
    goto_button_ = new QPushButton("开始飞往目标");
    stop_goto_button_ = new QPushButton("停止");

    goto_layout->addWidget(new QLabel("X(m)"), 0, 0);
    goto_layout->addWidget(goal_x_, 0, 1);
    goto_layout->addWidget(new QLabel("Y(m)"), 0, 2);
    goto_layout->addWidget(goal_y_, 0, 3);
    goto_layout->addWidget(new QLabel("Z(m)"), 1, 0);
    goto_layout->addWidget(goal_z_, 1, 1);
    goto_layout->addWidget(new QLabel("Yaw(°)"), 1, 2);
    goto_layout->addWidget(goal_yaw_deg_, 1, 3);
    goto_layout->addWidget(goto_button_, 2, 0, 1, 2);
    goto_layout->addWidget(stop_goto_button_, 2, 2, 1, 2);
    goto_group->setLayout(goto_layout);
    
    nav_layout->addWidget(spec_group);
    nav_layout->addWidget(goto_group);
    nav_layout->addStretch();
    navigation_page->setLayout(nav_layout);

    // 第二页：自动起飞 + 逃逸功能
    QWidget* escape_page = new QWidget();
    QVBoxLayout* escape_layout = new QVBoxLayout();
    
    // ===== 自动起飞控制 =====
    QGroupBox* takeoff_group = new QGroupBox("自动起飞控制");
    QGridLayout* auto_takeoff_layout = new QGridLayout();
    
    auto_takeoff_height_ = new QDoubleSpinBox();
    auto_takeoff_height_->setRange(1.0, 20.0);
    auto_takeoff_height_->setValue(3.0);
    auto_takeoff_height_->setSuffix(" m");
    auto_takeoff_height_->setDecimals(1);
    
    auto_takeoff_button_ = new QPushButton("自动起飞到指定高度");
    auto_takeoff_button_->setStyleSheet("QPushButton { background-color: #4CAF50; color: white; font-weight: bold; padding: 8px; }");
    
    auto_takeoff_layout->addWidget(new QLabel("目标高度:"), 0, 0);
    auto_takeoff_layout->addWidget(auto_takeoff_height_, 0, 1);
    auto_takeoff_layout->addWidget(auto_takeoff_button_, 1, 0, 1, 2);
    takeoff_group->setLayout(auto_takeoff_layout);
    
    // ===== 逃逸轨迹控制 =====
    QGroupBox* escape_group = new QGroupBox("一键逃逸轨迹");
    QGridLayout* escape_grid = new QGridLayout();
    
    // 轨迹类型选择
    escape_type_combo_ = new QComboBox();
    escape_type_combo_->addItem("蛇形轨迹", static_cast<int>(SNAKE_PATTERN));
    escape_type_combo_->addItem("螺旋轨迹", static_cast<int>(SPIRAL_PATTERN));
    
    // 轨迹参数
    escape_amplitude_ = new QDoubleSpinBox();
    escape_amplitude_->setRange(0.5, 10.0);
    escape_amplitude_->setValue(2.0);
    escape_amplitude_->setSuffix(" m");
    escape_amplitude_->setDecimals(1);
    
    escape_frequency_ = new QDoubleSpinBox();
    escape_frequency_->setRange(0.1, 2.0);
    escape_frequency_->setValue(0.5);
    escape_frequency_->setSuffix(" Hz");
    escape_frequency_->setDecimals(2);
    
    escape_speed_ = new QDoubleSpinBox();
    escape_speed_->setRange(1.0, 8.0);
    escape_speed_->setValue(3.0);
    escape_speed_->setSuffix(" m/s");
    escape_speed_->setDecimals(1);
    
    escape_climb_rate_ = new QDoubleSpinBox();
    escape_climb_rate_->setRange(0.0, 3.0);
    escape_climb_rate_->setValue(1.0);
    escape_climb_rate_->setSuffix(" m/s");
    escape_climb_rate_->setDecimals(1);
    
    escape_duration_ = new QSpinBox();
    escape_duration_->setRange(5, 120);
    escape_duration_->setValue(30);
    escape_duration_->setSuffix(" 秒");
    
    // 控制按钮
    escape_button_ = new QPushButton("🚁 一键逃逸");
    stop_escape_button_ = new QPushButton("⏹ 停止逃逸");
    escape_button_->setStyleSheet("QPushButton { background-color: #FF6B6B; color: white; font-weight: bold; padding: 10px; font-size: 14px; }");
    stop_escape_button_->setStyleSheet("QPushButton { background-color: #FFA500; color: white; font-weight: bold; padding: 10px; }");
    
    // 布局
    escape_grid->addWidget(new QLabel("轨迹类型:"), 0, 0);
    escape_grid->addWidget(escape_type_combo_, 0, 1);
    escape_grid->addWidget(new QLabel("轨迹振幅:"), 1, 0);
    escape_grid->addWidget(escape_amplitude_, 1, 1);
    escape_grid->addWidget(new QLabel("轨迹频率:"), 2, 0);
    escape_grid->addWidget(escape_frequency_, 2, 1);
    escape_grid->addWidget(new QLabel("飞行速度:"), 3, 0);
    escape_grid->addWidget(escape_speed_, 3, 1);
    escape_grid->addWidget(new QLabel("爬升速率:"), 4, 0);
    escape_grid->addWidget(escape_climb_rate_, 4, 1);
    escape_grid->addWidget(new QLabel("持续时间:"), 5, 0);
    escape_grid->addWidget(escape_duration_, 5, 1);
    
    QHBoxLayout* escape_buttons = new QHBoxLayout();
    escape_buttons->addWidget(escape_button_);
    escape_buttons->addWidget(stop_escape_button_);
    
    escape_grid->addLayout(escape_buttons, 6, 0, 1, 2);
    escape_group->setLayout(escape_grid);
    
    escape_layout->addWidget(takeoff_group);
    escape_layout->addWidget(escape_group);
    escape_layout->addStretch();
    escape_page->setLayout(escape_layout);
    
    // 添加页面到标签控件
    tab_widget_->addTab(navigation_page, "🎯 导航控制");
    tab_widget_->addTab(escape_page, "🚁 逃逸功能");

    // ===== 日志终端窗口 =====
    QGroupBox* log_group = new QGroupBox("系统日志");
    QVBoxLayout* log_layout = new QVBoxLayout();
    
    log_terminal_ = new QTextEdit();
    log_terminal_->setMaximumHeight(150);
    log_terminal_->setReadOnly(true);
    log_terminal_->setStyleSheet(
        "QTextEdit { "
        "background-color: #1e1e1e; "
        "color: #ffffff; "
        "font-family: 'Courier New', monospace; "
        "font-size: 10px; "
        "border: 1px solid #444444; "
        "}"
    );
    
    clear_log_button_ = new QPushButton("清空日志");
    clear_log_button_->setMaximumWidth(80);
    clear_log_button_->setStyleSheet("QPushButton { background-color: #666666; color: white; }");
    
    QHBoxLayout* log_controls = new QHBoxLayout();
    log_controls->addWidget(new QLabel("日志输出:"));
    log_controls->addStretch();
    log_controls->addWidget(clear_log_button_);
    
    log_layout->addLayout(log_controls);
    log_layout->addWidget(log_terminal_);
    log_group->setLayout(log_layout);

    // ===== 统一加入主布局并设置 =====
    main_layout->addWidget(status_group);
    main_layout->addWidget(control_group);
    main_layout->addWidget(tab_widget_);  // 添加翻页控件
    main_layout->addWidget(log_group);    // 添加日志终端
    main_layout->addStretch();
    setLayout(main_layout);

    // 连接信号槽
    connect(arm_button_, SIGNAL(clicked()), this, SLOT(on_arm_button_clicked()));
    connect(disarm_button_, SIGNAL(clicked()), this, SLOT(on_disarm_button_clicked()));
    connect(takeoff_button_, SIGNAL(clicked()), this, SLOT(on_takeoff_button_clicked()));
    connect(land_button_, SIGNAL(clicked()), this, SLOT(on_land_button_clicked()));
    connect(offboard_button_, SIGNAL(clicked()), this, SLOT(on_offboard_button_clicked()));
    connect(mission_button_, SIGNAL(clicked()), this, SLOT(on_mission_button_clicked()));
    connect(goto_button_, SIGNAL(clicked()), this, SLOT(on_goto_button_clicked()));
    connect(stop_goto_button_, SIGNAL(clicked()), this, SLOT(on_stop_goto_button_clicked()));
    connect(reset_world_button_, SIGNAL(clicked()), this, SLOT(on_reset_world_button_clicked()));
    connect(reset_ekf_button_, SIGNAL(clicked()), this, SLOT(on_reset_ekf_button_clicked()));

    // 新增：轨迹清空按钮
    connect(clear_trajectory_button_, SIGNAL(clicked()), this, SLOT(clear_trajectory()));

    
    // 新增：逃逸功能信号槽
    connect(auto_takeoff_button_, SIGNAL(clicked()), this, SLOT(on_auto_takeoff_button_clicked()));
    connect(escape_button_, SIGNAL(clicked()), this, SLOT(on_escape_button_clicked()));
    connect(stop_escape_button_, SIGNAL(clicked()), this, SLOT(on_stop_escape_button_clicked()));
    connect(escape_type_combo_, SIGNAL(currentIndexChanged(int)), this, SLOT(on_escape_type_changed()));
    
    // 日志终端信号槽
    connect(clear_log_button_, SIGNAL(clicked()), this, SLOT(clear_log()));
    
    // 初始化日志
    log_info("无人机控制面板已启动");
}

void DroneControlPanel::setup_ros()
{
    // 构建话题前缀
    std::string mavros_prefix = uav1_namespace_ + "/mavros/";
     // 服务客户端
    arming_client_  = nh_.serviceClient<mavros_msgs::CommandBool>(mavros_prefix + "cmd/arming");
    takeoff_client_ = nh_.serviceClient<mavros_msgs::CommandTOL>(mavros_prefix + "cmd/takeoff");
    land_client_    = nh_.serviceClient<mavros_msgs::CommandTOL>(mavros_prefix + "cmd/land");
    set_mode_client_= nh_.serviceClient<mavros_msgs::SetMode>(mavros_prefix + "set_mode");
    reset_world_client_ = nh_.serviceClient<std_srvs::Empty>("/gazebo/reset_world");  // 这个保持不变

    // 订阅者
    state_sub_   = nh_.subscribe(mavros_prefix + "state", 10, &DroneControlPanel::state_callback, this);
    battery_sub_ = nh_.subscribe(mavros_prefix + "battery", 10, &DroneControlPanel::battery_callback, this);
    pose_sub_    = nh_.subscribe(mavros_prefix + "local_position/pose", 10, &DroneControlPanel::pose_callback, this);
    ekf_status_sub_ = nh_.subscribe(mavros_prefix + "estimator_status", 10, &DroneControlPanel::ekf_status_callback, this);

    // setpoint_raw/local 发布器（PX4 内部控制器）
    raw_sp_pub_ = nh_.advertise<mavros_msgs::PositionTarget>(mavros_prefix + "setpoint_raw/local", 10);
    
    // 轨迹显示发布器 - 添加UAV1前缀以区分不同无人机
    trajectory_pub_ = nh_.advertise<nav_msgs::Path>(uav1_namespace_ + "_trajectory_path", 10);
    trajectory_marker_pub_ = nh_.advertise<visualization_msgs::Marker>(uav1_namespace_ + "_trajectory_marker", 10);
    
    // 初始化轨迹路径
    trajectory_path_.header.frame_id = "map";  // 或者使用你的坐标系
   

    // // 服务客户端
    // arming_client_  = nh_.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
    // takeoff_client_ = nh_.serviceClient<mavros_msgs::CommandTOL>("mavros/cmd/takeoff");
    // land_client_    = nh_.serviceClient<mavros_msgs::CommandTOL>("mavros/cmd/land");
    // set_mode_client_= nh_.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");
    // reset_world_client_ = nh_.serviceClient<std_srvs::Empty>("/gazebo/reset_world");

    // // 订阅者
    // state_sub_   = nh_.subscribe("mavros/state", 10, &DroneControlPanel::state_callback, this);
    // battery_sub_ = nh_.subscribe("mavros/battery", 10, &DroneControlPanel::battery_callback, this);
    // pose_sub_    = nh_.subscribe("mavros/local_position/pose", 10, &DroneControlPanel::pose_callback, this);
    // ekf_status_sub_ = nh_.subscribe("mavros/estimator_status", 10, &DroneControlPanel::ekf_status_callback, this);

    // // setpoint_raw/local 发布器（PX4 内部控制器）
    // raw_sp_pub_ = nh_.advertise<mavros_msgs::PositionTarget>("mavros/setpoint_raw/local", 10);
    
    // // 轨迹显示发布器
    // trajectory_pub_ = nh_.advertise<nav_msgs::Path>("drone_trajectory_path", 10);
    // trajectory_marker_pub_ = nh_.advertise<visualization_msgs::Marker>("drone_trajectory_marker", 10);
    
    // // 初始化轨迹路径
    // trajectory_path_.header.frame_id = "map";  // 或者使用你的坐标系
    

    // 初始化轨迹相关变量
    last_trajectory_update_ = ros::Time::now();
    last_trajectory_publish_ = ros::Time::now();
    trajectory_dirty_ = false;
    
    // 预分配内存
    trajectory_points_.reserve(MAX_TRAJECTORY_POINTS);
    trajectory_path_.poses.reserve(MAX_TRAJECTORY_POINTS);

}


void DroneControlPanel::state_callback(const mavros_msgs::State::ConstPtr& msg)
{
    current_state_ = *msg;
}

void DroneControlPanel::battery_callback(const sensor_msgs::BatteryState::ConstPtr& msg)
{
    battery_state_ = *msg;
}

void DroneControlPanel::pose_callback(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    current_pose_ = *msg;
        // 更新轨迹记录
    update_trajectory();
}

void DroneControlPanel::ekf_status_callback(const mavros_msgs::EstimatorStatus::ConstPtr& msg)
{
    ekf_status_ = *msg;
}

bool DroneControlPanel::check_preflight_conditions()
{
    // 检查连接状态
    if (!current_state_.connected) {
        log_error("预检查失败：FCU未连接，请检查MAVROS连接状态");
        return false;
    }
    
    // 检查是否还在等待EKF收敛
    if (waiting_for_ekf_) {
        // 优先检查EKF实际状态，如果已经收敛就取消等待
        if (check_ekf_ready_silent()) {
            waiting_for_ekf_ = false;
            log_success("EKF状态正常，已取消等待");
        } else {
            double elapsed = (ros::Time::now() - reset_time_).toSec();
            if (elapsed < EKF_WAIT_TIME) {
                // 提供选项让用户跳过等待
                QMessageBox msgBox;
                msgBox.setWindowTitle("等待EKF收敛");
                msgBox.setText(QString("复位后等待EKF收敛，剩余时间: %1 秒\n\n"
                               "EKF状态检查：\n"
                               "• 姿态: %2\n"
                               "• 水平速度: %3\n"
                               "• 水平位置: %4\n\n"
                               "如果QGC显示ready to fly，可以跳过等待")
                        .arg(EKF_WAIT_TIME - elapsed, 0, 'f', 1)
                        .arg(ekf_status_.attitude_status_flag ? "✓" : "✗")
                        .arg(ekf_status_.velocity_horiz_status_flag ? "✓" : "✗")  
                        .arg(ekf_status_.pos_horiz_rel_status_flag ? "✓" : "✗"));
                msgBox.setStandardButtons(QMessageBox::Yes | QMessageBox::No);
                msgBox.setDefaultButton(QMessageBox::No);
                msgBox.button(QMessageBox::Yes)->setText("跳过等待");
                msgBox.button(QMessageBox::No)->setText("继续等待");
                
                if (msgBox.exec() == QMessageBox::Yes) {
                    waiting_for_ekf_ = false;
                    log_warning("用户跳过EKF等待，请谨慎操作");
                } else {
                    log_warning(QString("等待EKF收敛，剩余时间: %1秒").arg(EKF_WAIT_TIME - elapsed, 0, 'f', 1));
                    return false;
                }
            } else {
                waiting_for_ekf_ = false;
            }
        }
    }
    
    // 检查电池状态
    if (battery_state_.percentage > 0 && battery_state_.percentage < 0.15) {
        log_error("预检查失败：电池电量过低(<15%)，请更换电池");
        return false;
    }
    
    // 检查位置估计是否有效
    ros::Time now = ros::Time::now();
    if ((now - current_pose_.header.stamp).toSec() > 2.0) {
        log_error("预检查失败：位置估计数据过旧或无效，请检查传感器连接和EKF状态");
        return false;
    }
    
    // 检查高度是否合理（避免异常值）
    if (std::abs(current_pose_.pose.position.z) > 100.0) {
        log_error("预检查失败：高度估计异常，请重新校准或重置EKF原点");
        return false;
    }
    
    // 检查EKF状态
    if (!check_ekf_ready()) {
        return false;
    }
    
    return true;
}

// 分离路径更新和RViz发布
void DroneControlPanel::update_trajectory_path()
{
    trajectory_path_.header.stamp = ros::Time::now();
    trajectory_path_.poses.clear();
    trajectory_path_.poses.reserve(trajectory_points_.size());  // 预分配内存
    
    for (const auto& point : trajectory_points_) {
        geometry_msgs::PoseStamped pose;
        pose.header = trajectory_path_.header;
        pose.pose.position = point;
        pose.pose.orientation.w = 1.0;  // 默认朝向
        trajectory_path_.poses.push_back(pose);
    }
}

// 降低频率的RViz发布
void DroneControlPanel::publish_trajectory_to_rviz()
{
    if (trajectory_points_.empty()) {
        return;
    }
    
    // 发布路径（降采样以减少RViz负担）
    publish_trajectory();
    
    // 仅在轨迹有显著变化时发布标记
    static size_t last_published_size = 0;
    if (trajectory_points_.size() != last_published_size || 
        trajectory_points_.size() % 50 == 0) {  // 每50个点更新一次标记
        publish_trajectory_markers();
        last_published_size = trajectory_points_.size();
    }
}


// 优化后的轨迹更新函数
void DroneControlPanel::update_trajectory()
{
    // return;
    ros::Time now = ros::Time::now();
    
    // 控制轨迹更新频率，避免过于密集
    if ((now - last_trajectory_update_).toSec() < TRAJECTORY_UPDATE_INTERVAL) {
        return;
    }
    
    // 只有在无人机解锁且位置有效时才记录轨迹
    if (!current_state_.armed || !current_state_.connected) {
        return;
    }
    
    // 检查位置数据是否有效和新鲜
    if (std::abs(current_pose_.pose.position.x) > 1000.0 || 
        std::abs(current_pose_.pose.position.y) > 1000.0 || 
        std::abs(current_pose_.pose.position.z) > 1000.0 ||
        (now - current_pose_.header.stamp).toSec() > 0.5) {  // 位置数据不能超过500ms
        return;  // 跳过异常或过旧的位置数据
    }
    
    // 添加新的轨迹点
    geometry_msgs::Point new_point;
    new_point.x = current_pose_.pose.position.x;
    new_point.y = current_pose_.pose.position.y;
    new_point.z = current_pose_.pose.position.z;
    
    // 检查是否与上一个点距离足够远（避免重复点和减少点数）
    bool should_add = true;
    if (!trajectory_points_.empty()) {
        const auto& last_point = trajectory_points_.back();
        double distance = std::sqrt(
            std::pow(new_point.x - last_point.x, 2) +
            std::pow(new_point.y - last_point.y, 2) +
            std::pow(new_point.z - last_point.z, 2)
        );
        
        should_add = (distance >= TRAJECTORY_DISTANCE_THRESHOLD);
    }
    
    if (should_add) {
        // 使用更高效的内存管理
        if (trajectory_points_.size() >= MAX_TRAJECTORY_POINTS) {
            // 一次性删除多个旧点，减少频繁删除操作
            size_t points_to_remove = MAX_TRAJECTORY_POINTS / 4;  // 删除1/4的旧点
            trajectory_points_.erase(trajectory_points_.begin(), 
                                   trajectory_points_.begin() + points_to_remove);
        }
        
        trajectory_points_.push_back(new_point);
        trajectory_dirty_ = true;  // 标记需要重新发布
        
        // 更新路径消息（但不立即发布）
        update_trajectory_path();
    }
    
    last_trajectory_update_ = now;
    
    // 控制RViz发布频率
    if (trajectory_dirty_ && 
        (now - last_trajectory_publish_).toSec() > TRAJECTORY_PUBLISH_INTERVAL) {
        publish_trajectory_to_rviz();
        last_trajectory_publish_ = now;
        trajectory_dirty_ = false;
    }
}


// 优化的轨迹发布（可选择降采样）
void DroneControlPanel::publish_trajectory()
{
    if (trajectory_path_.poses.empty()) {
        return;
    }
    
    // 对于大量点的轨迹，进行降采样
    if (trajectory_path_.poses.size() > 200) {
        nav_msgs::Path sampled_path = trajectory_path_;
        sampled_path.poses.clear();
        
        // 每隔几个点取一个（保持首尾点）
        size_t step = trajectory_path_.poses.size() / 150;  // 最多保留150个点用于显示
        step = std::max(step, size_t(1));
        
        for (size_t i = 0; i < trajectory_path_.poses.size(); i += step) {
            sampled_path.poses.push_back(trajectory_path_.poses[i]);
        }
        
        // 确保包含最后一个点
        if (!sampled_path.poses.empty() && 
            sampled_path.poses.back().header.stamp != trajectory_path_.poses.back().header.stamp) {
            sampled_path.poses.push_back(trajectory_path_.poses.back());
        }
        
        trajectory_pub_.publish(sampled_path);
    } else {
        trajectory_pub_.publish(trajectory_path_);
    }
}

// 优化的标记发布
void DroneControlPanel::publish_trajectory_markers()
{
    if (trajectory_points_.empty()) {
        return;
    }
    
    // 线条标记 - 使用降采样的点
    visualization_msgs::Marker line_marker;
    line_marker.header.frame_id = "map";
    line_marker.header.stamp = ros::Time::now();
    line_marker.ns = "drone_trajectory";
    line_marker.id = 0;
    line_marker.type = visualization_msgs::Marker::LINE_STRIP;
    line_marker.action = visualization_msgs::Marker::ADD;
    
    // 设置线条属性
    line_marker.scale.x = 0.05;
    line_marker.color.r = 0.0;
    line_marker.color.g = 1.0;
    line_marker.color.b = 0.0;
    line_marker.color.a = 0.8;
    line_marker.pose.orientation.w = 1.0;
    
    // 降采样添加点（避免RViz渲染过多点）
    size_t step = std::max(size_t(1), trajectory_points_.size() / 100);
    for (size_t i = 0; i < trajectory_points_.size(); i += step) {
        line_marker.points.push_back(trajectory_points_[i]);
    }
    
    // 确保包含最后一个点
    if (!line_marker.points.empty() && trajectory_points_.size() > 1) {
        line_marker.points.push_back(trajectory_points_.back());
    }
    
    trajectory_marker_pub_.publish(line_marker);
    
    // 只在必要时发布起点和终点标记
    publish_start_end_markers();
}

// 起点终点标记（降低更新频率）
void DroneControlPanel::publish_start_end_markers()
{
    if (trajectory_points_.size() < 2) {
        return;
    }
    
    ros::Time now = ros::Time::now();
    
    // 起点标记（蓝色球）
    visualization_msgs::Marker start_marker;
    start_marker.header.frame_id = "map";
    start_marker.header.stamp = now;
    start_marker.ns = "drone_trajectory";
    start_marker.id = 1;
    start_marker.type = visualization_msgs::Marker::SPHERE;
    start_marker.action = visualization_msgs::Marker::ADD;
    
    start_marker.pose.position = trajectory_points_.front();
    start_marker.pose.orientation.w = 1.0;
    
    start_marker.scale.x = 0.2;
    start_marker.scale.y = 0.2;
    start_marker.scale.z = 0.2;
    
    start_marker.color.r = 0.0;
    start_marker.color.g = 0.0;
    start_marker.color.b = 1.0;
    start_marker.color.a = 1.0;
    
    trajectory_marker_pub_.publish(start_marker);
    
    // 终点标记（红色球）
    visualization_msgs::Marker end_marker = start_marker;
    end_marker.id = 2;
    end_marker.pose.position = trajectory_points_.back();
    end_marker.color.r = 1.0;
    end_marker.color.g = 0.0;
    end_marker.color.b = 0.0;
    
    trajectory_marker_pub_.publish(end_marker);
}

// 优化的清空轨迹函数
void DroneControlPanel::clear_trajectory()
{
    if (trajectory_points_.empty()) {
        log_info("轨迹已经是空的");
        return;
    }
    
    // 清空轨迹数据
    trajectory_points_.clear();
    trajectory_path_.poses.clear();
    trajectory_dirty_ = false;
    
    // 发布空的标记来清除RViz中的显示
    visualization_msgs::Marker clear_marker;
    clear_marker.header.frame_id = "map";
    clear_marker.header.stamp = ros::Time::now();
    clear_marker.ns = "drone_trajectory";
    clear_marker.action = visualization_msgs::Marker::DELETEALL;
    
    trajectory_marker_pub_.publish(clear_marker);
    
    // 发布空路径
    trajectory_path_.header.stamp = ros::Time::now();
    trajectory_pub_.publish(trajectory_path_);
    
    log_info("飞行轨迹已清空");
}

bool DroneControlPanel::check_ekf_ready()
{
    // 检查关键的EKF标志位
    if (!ekf_status_.attitude_status_flag) {
        log_error("EKF未就绪：姿态估计未收敛，请等待或重新校准IMU");
        return false;
    }
    
    if (!ekf_status_.velocity_horiz_status_flag) {
        log_error("EKF未就绪：水平速度估计未收敛，请等待或检查位置传感器");
        return false;
    }
    
    if (!ekf_status_.pos_horiz_rel_status_flag) {
        log_error("EKF未就绪：水平位置估计未收敛，请等待或重置EKF原点");
        return false;
    }
    
    return true;
}

bool DroneControlPanel::check_ekf_ready_silent()
{
    // 静默检查EKF状态，不显示错误消息
    return ekf_status_.attitude_status_flag && 
           ekf_status_.velocity_horiz_status_flag && 
           ekf_status_.pos_horiz_rel_status_flag;
}



void DroneControlPanel::update_status()
{
    // 连接状态
    if (current_state_.connected) {
        connection_status_->setText("连接状态: 已连接");
        connection_status_->setStyleSheet("color: green; font-weight: bold;");
    } else {
        connection_status_->setText("连接状态: 未连接");
        connection_status_->setStyleSheet("color: red; font-weight: bold;");
    }

    // 飞行模式
    flight_mode_->setText(QString("飞行模式: %1").arg(QString::fromStdString(current_state_.mode)));

    // 解锁状态
    if (current_state_.armed) {
        armed_status_->setText("解锁状态: 已解锁");
        armed_status_->setStyleSheet("color: green; font-weight: bold;");
    } else {
        armed_status_->setText("解锁状态: 未解锁");
        armed_status_->setStyleSheet("color: red; font-weight: bold;");
    }

    // EKF状态显示
    QString ekf_text = "EKF: ";
    QString ekf_style = "color: ";
    
    int good_flags = 0;
    if (ekf_status_.attitude_status_flag) {
        ekf_text += "姿态✓ ";
        good_flags++;
    } else {
        ekf_text += "姿态✗ ";
    }
    
    if (ekf_status_.velocity_horiz_status_flag) {
        ekf_text += "水平速度✓ ";
        good_flags++;
    } else {
        ekf_text += "水平速度✗ ";
    }
    
    if (ekf_status_.pos_horiz_rel_status_flag) {
        ekf_text += "水平位置✓";
        good_flags++;
    } else {
        ekf_text += "水平位置✗";
    }
    
    if (good_flags == 3) {
        ekf_style += "green; font-weight: bold;";
    } else if (good_flags >= 1) {
        ekf_style += "orange; font-weight: bold;";
    } else {
        ekf_style += "red; font-weight: bold;";
    }
    
    ekf_status_label_->setText(ekf_text);
    ekf_status_label_->setStyleSheet(ekf_style);

    // 位置数据时间戳
    ros::Time now = ros::Time::now();
    double age = (now - current_pose_.header.stamp).toSec();
    QString timestamp_text = QString("位置数据: %1秒前").arg(age, 0, 'f', 2);
    QString timestamp_style = "color: ";
    if (age < 1.0) {
        timestamp_style += "green;";
    } else if (age < 3.0) {
        timestamp_style += "orange;";
    } else {
        timestamp_style += "red;";
    }
    pose_timestamp_label_->setText(timestamp_text);
    pose_timestamp_label_->setStyleSheet(timestamp_style);

    // 电池状态
    if (battery_state_.percentage > 0) {
        int percentage = static_cast<int>(battery_state_.percentage * 100);
        battery_bar_->setValue(percentage);
        if (percentage > 30) battery_bar_->setStyleSheet("");
        else if (percentage > 15) battery_bar_->setStyleSheet("QProgressBar::chunk { background-color: orange; }");
        else battery_bar_->setStyleSheet("QProgressBar::chunk { background-color: red; }");
    }

    // 位置信息
    altitude_label_->setText(QString("高度: %1 m").arg(current_pose_.pose.position.z, 0, 'f', 2));
    position_label_->setText(QString("位置: (%1, %2, %3)")
                             .arg(current_pose_.pose.position.x, 0, 'f', 2)
                             .arg(current_pose_.pose.position.y, 0, 'f', 2)
                             .arg(current_pose_.pose.position.z, 0, 'f', 2));

    // 等待状态提示
    if (waiting_for_ekf_) {
        double remaining = EKF_WAIT_TIME - (ros::Time::now() - reset_time_).toSec();
        if (remaining > 0 && !check_ekf_ready_silent()) {
            setWindowTitle(QString("无人机控制面板 - 等待EKF收敛 (%1s)")
                          .arg(remaining, 0, 'f', 1));
        } else {
            waiting_for_ekf_ = false;
            setWindowTitle("无人机控制面板 - EKF已就绪");
        }
    } else if (escape_active_) {
        QString pattern = (current_escape_type_ == SNAKE_PATTERN) ? "蛇形" : "螺旋";
        double elapsed = (ros::Time::now() - escape_start_time_).toSec();
        double remaining = escape_duration_->value() - elapsed;
        setWindowTitle(QString("无人机控制面板 - 🚁 %1逃逸中 (%2s)")
                      .arg(pattern).arg(remaining, 0, 'f', 1));
    } else if (auto_takeoff_active_) {
        setWindowTitle("无人机控制面板 - 🛫 自动起飞中");
    } else if (goto_active_) {
        setWindowTitle("无人机控制面板 - 🎯 导航中");
    } else {
        setWindowTitle("无人机控制面板");
    }
}

// ===== 基础控制 =====

void DroneControlPanel::on_arm_button_clicked()
{
    // 预检查
    if (!check_preflight_conditions()) {
        return;
    }
    
    // 最终确认（保留这个确认弹窗，因为解锁是危险操作）
    QMessageBox::StandardButton reply = QMessageBox::question(
        this, "确认解锁", 
        "即将解锁无人机，请确保：\n"
        "1. 飞行环境安全\n"
        "2. 螺旋桨完好\n"
        "3. EKF状态正常\n"
        "4. 准备接管控制\n\n"
        "确定要解锁吗？",
        QMessageBox::Yes | QMessageBox::No
    );
    
    if (reply != QMessageBox::Yes) {
        log_info("用户取消解锁操作");
        return;
    }
    
    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;
    if (arming_client_.call(arm_cmd) && arm_cmd.response.success) {
        log_success("无人机解锁成功");
    } else {
        log_error("无人机解锁失败 - 可能原因：EKF状态未收敛、传感器校准异常、安全检查未通过或电池电量过低");
    }
}

void DroneControlPanel::on_disarm_button_clicked()
{
    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = false;
    if (arming_client_.call(arm_cmd) && arm_cmd.response.success) {
        log_success("无人机锁定成功");
    } else {
        log_error("无人机锁定失败（可能正在飞行中）");
    }
}

void DroneControlPanel::on_takeoff_button_clicked()
{
    if (!check_preflight_conditions()) {
        return;
    }
    
    mavros_msgs::CommandTOL takeoff_cmd;
    takeoff_cmd.request.altitude = takeoff_altitude_->text().toFloat();
    if (takeoff_client_.call(takeoff_cmd) && takeoff_cmd.response.success) {
        log_success(QString("起飞命令发送成功，目标高度：%1m").arg(takeoff_cmd.request.altitude));
    } else {
        log_error("起飞命令发送失败，请检查解锁状态和EKF");
    }
}

void DroneControlPanel::on_land_button_clicked()
{
    mavros_msgs::CommandTOL land_cmd;
    if (land_client_.call(land_cmd) && land_cmd.response.success) {
        log_success("降落命令发送成功");
    } else {
        log_error("降落命令发送失败");
    }
}

void DroneControlPanel::on_offboard_button_clicked()
{
    if (!check_preflight_conditions()) {
        return;
    }
    
    mavros_msgs::SetMode mode_cmd;
    mode_cmd.request.custom_mode = "OFFBOARD";
    if (set_mode_client_.call(mode_cmd) && mode_cmd.response.mode_sent) {
        log_success("成功切换到OFFBOARD模式");
    } else {
        log_error("切换到OFFBOARD模式失败");
    }
}

void DroneControlPanel::on_mission_button_clicked()
{
    mavros_msgs::SetMode mode_cmd;
    mode_cmd.request.custom_mode = "AUTO.MISSION";
    if (set_mode_client_.call(mode_cmd) && mode_cmd.response.mode_sent) {
        log_success("成功切换到任务模式");
    } else {
        log_error("切换到任务模式失败");
    }
}

void DroneControlPanel::on_reset_world_button_clicked()
{
    // 安全检查：确保无人机已经降落和锁定
    if (current_state_.armed) {
        log_error("复位被拒绝：请先降落并锁定无人机再复位世界");
        return;
    }
    
    QMessageBox::StandardButton reply = QMessageBox::warning(
        this, "确认复位", 
        "即将复位Gazebo仿真世界！\n\n"
        "这将：\n"
        "• 重置所有物体位置\n"
        "• 清除物理状态\n"
        "• 清空飞行轨迹\n"
        "• 可能需要等待EKF重新收敛\n\n"
        "确定要继续吗？",
        QMessageBox::Yes | QMessageBox::No
    );
    
    if (reply != QMessageBox::Yes) {
        log_info("用户取消复位操作");
        return;
    }
    
    std_srvs::Empty srv;
    if (reset_world_client_.call(srv)) {
        // 设置等待状态，但允许通过EKF状态检查提前结束
        waiting_for_ekf_ = true;
        reset_time_ = ros::Time::now();
        
        // 清空轨迹
        clear_trajectory();
        
        log_success("Gazebo仿真世界复位成功！轨迹已清空，系统将监控EKF状态，收敛后自动解除限制");
        
        // 停止所有自动控制
        goto_active_ = false;
        hold_active_ = false;
        auto_takeoff_active_ = false;
        escape_active_ = false;
        
        // 清除待发送通知
        pending_goto_complete_ = false;
        pending_takeoff_complete_ = false;
        pending_escape_complete_ = false;
        
    } else {
        log_error("复位仿真世界失败！请检查Gazebo是否正在运行和ROS服务连接状态");
    }
}

void DroneControlPanel::on_reset_ekf_button_clicked()
{
    if (current_state_.armed) {
        log_error("EKF重置被拒绝：请先降落并锁定无人机");
        return;
    }
    
    // 仅在日志中说明，不弹窗
    log_info("EKF原点重置：在PX4中可通过重启SITL或QGroundControl校准传感器实现");
        
    // 设置等待状态，即使没有实际重置EKF
    waiting_for_ekf_ = true;
    reset_time_ = ros::Time::now();
    
    // 停止所有自动控制
    goto_active_ = false;
    hold_active_ = false;
    auto_takeoff_active_ = false;
    escape_active_ = false;
    
    // 清除待发送通知
    pending_goto_complete_ = false;
    pending_takeoff_complete_ = false;
    pending_escape_complete_ = false;
}

// ===== 辅助方法 =====

double DroneControlPanel::get_current_yaw_rad() const
{
    const auto& q = current_pose_.pose.orientation;
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

void DroneControlPanel::send_position_target(double x, double y, double z, double yaw_rad)
{
    mavros_msgs::PositionTarget p;
    p.header.stamp = ros::Time::now();
    p.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;

    // 仅使用 位置 + yaw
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

    raw_sp_pub_.publish(p);
}

void DroneControlPanel::send_velocity_target(double vx, double vy, double vz, double yaw_rad)
{
    mavros_msgs::PositionTarget p;
    p.header.stamp = ros::Time::now();
    p.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;

    // 仅使用 速度 + yaw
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

    raw_sp_pub_.publish(p);
}

bool DroneControlPanel::ensure_offboard_and_armed()
{
    // 首先检查预检查条件
    if (!check_preflight_conditions()) {
        return false;
    }
    
    // 预流：发送当前位置保持（而不是零速度），防止位置跳变
    double current_yaw = get_current_yaw_rad();
    log_info("开始预流，发送当前位置保持指令...");
    
    for (int i = 0; i < 50; ++i) {  // 增加预流时间到1秒
        send_position_target(
            current_pose_.pose.position.x,
            current_pose_.pose.position.y, 
            current_pose_.pose.position.z,
            current_yaw
        );
        ros::Duration(0.02).sleep();
        ros::spinOnce();  // 处理回调，更新状态
    }

    mavros_msgs::SetMode mode_cmd; 
    mode_cmd.request.custom_mode = "OFFBOARD";
    if (!(set_mode_client_.call(mode_cmd) && mode_cmd.response.mode_sent)) {
        log_error("无法切换到OFFBOARD模式");
        return false;
    }
    
    log_success("已切换到OFFBOARD模式");

    if (!current_state_.armed) {
        mavros_msgs::CommandBool arm_cmd; 
        arm_cmd.request.value = true;
        if (!(arming_client_.call(arm_cmd) && arm_cmd.response.success)) {
            log_error("无法解锁，请检查EKF状态");
            return false;
        }
        log_success("无人机已解锁");
    }
    
    return true;
}

double DroneControlPanel::get_target_yaw_rad() const
{
    // 从目标四元数取 yaw（仅 z,w 用于绕 Z 旋转）
    double sz = target_pose_.pose.orientation.z;
    double cw = target_pose_.pose.orientation.w;
    return std::atan2(2.0 * cw * sz, 1.0 - 2.0 * sz * sz);
}

// ===== Goto: 使用 setpoint_raw/local =====

void DroneControlPanel::on_goto_button_clicked()
{
    if (!check_preflight_conditions()) {
        return;
    }

    bool okx=false, oky=false, okz=false, okyaw=false;
    double gx = goal_x_->text().toDouble(&okx);
    double gy = goal_y_->text().toDouble(&oky);
    double gz = goal_z_->text().toDouble(&okz);
    double yaw_deg = goal_yaw_deg_->text().toDouble(&okyaw);
    if (!(okx && oky && okz && okyaw)) {
        log_error("输入错误：请输入有效的目标坐标与偏航角度");
        return;
    }

    // 保存目标（用于后续 yaw & 收敛判定）
    target_pose_.header.frame_id = current_pose_.header.frame_id.empty() ? "map" : current_pose_.header.frame_id;
    target_pose_.pose.position.x = gx;
    target_pose_.pose.position.y = gy;
    target_pose_.pose.position.z = gz;

    double yaw = deg2rad(yaw_deg);
    double cy = std::cos(yaw * 0.5);
    double sy = std::sin(yaw * 0.5);
    target_pose_.pose.orientation.x = 0;
    target_pose_.pose.orientation.y = 0;
    target_pose_.pose.orientation.z = sy;
    target_pose_.pose.orientation.w = cy;

    if (!ensure_offboard_and_armed()) {
        log_error("切换OFFBOARD模式或解锁失败");
        return;
    }

    goto_active_ = true;
    hold_active_ = false;
    auto_takeoff_active_ = false;
    escape_active_ = false;
    goto_start_time_ = ros::Time::now();
    
    // 清除待发送通知
    pending_goto_complete_ = false;
    pending_takeoff_complete_ = false;
    pending_escape_complete_ = false;

    log_success(QString("开始飞往目标点：(%1, %2, %3), 偏航: %4°")
               .arg(gx).arg(gy).arg(gz).arg(yaw_deg));
}

// 2. 修复 on_stop_goto_button_clicked() - 停止时切换到悬停保持
void DroneControlPanel::on_stop_goto_button_clicked()
{
    goto_active_ = false;
    auto_takeoff_active_ = false;
    escape_active_ = false;
    
    // 重要：切换到悬停保持，设置当前位置为目标
    if (current_state_.armed && current_state_.mode == "OFFBOARD") {
        hold_active_ = true;
        target_pose_.pose.position = current_pose_.pose.position;
        target_pose_.pose.orientation = current_pose_.pose.orientation;
        log_info("已停止所有自动控制，进入悬停保持模式");
    } else {
        hold_active_ = false;
        log_info("已停止所有自动控制");
    }
    
    // 清除待发送通知
    pending_goto_complete_ = false;
    pending_takeoff_complete_ = false;
    pending_escape_complete_ = false;
}
void DroneControlPanel::handle_pending_notifications()
{
    // 处理待发送的通知，使用日志系统而不是弹窗
    if (pending_goto_complete_) {
        pending_goto_complete_ = false;
        log_success("已到达目标点，进入悬停保持模式");
    }
    
    if (pending_takeoff_complete_) {
        pending_takeoff_complete_ = false;
        double target_height = auto_takeoff_height_->value();
        log_success(QString("自动起飞完成！到达目标高度 %1m，可以开始逃逸操作").arg(target_height));
    }
    
    if (pending_escape_complete_) {
        pending_escape_complete_ = false;
        log_success("逃逸轨迹执行完毕，进入悬停保持模式");
    }
}

// ===== 日志系统实现 =====

void DroneControlPanel::clear_log()
{
    log_terminal_->clear();
    log_info("日志已清空");
}

void DroneControlPanel::log_message(const QString& level, const QString& message)
{
    QString timestamp = QDateTime::currentDateTime().toString("hh:mm:ss");
    QString formatted_message = QString("[%1] %2: %3").arg(timestamp).arg(level).arg(message);
    
    // 设置颜色
    QString color;
    if (level == "INFO") color = "#00ff00";        // 绿色
    else if (level == "WARN") color = "#ffff00";   // 黄色
    else if (level == "ERROR") color = "#ff0000";  // 红色
    else if (level == "SUCCESS") color = "#00ffff"; // 青色
    else color = "#ffffff";                        // 白色
    
    log_terminal_->append(QString("<span style='color: %1;'>%2</span>").arg(color).arg(formatted_message));
    
    // 自动滚动到底部
    QScrollBar* scrollbar = log_terminal_->verticalScrollBar();
    scrollbar->setValue(scrollbar->maximum());
}

void DroneControlPanel::log_info(const QString& message)
{
    log_message("INFO", message);
}

void DroneControlPanel::log_warning(const QString& message)
{
    log_message("WARN", message);
}

void DroneControlPanel::log_error(const QString& message)
{
    log_message("ERROR", message);
}

void DroneControlPanel::log_success(const QString& message)
{
    log_message("SUCCESS", message);
}
void DroneControlPanel::publish_setpoint_tick()
{
    // 若在"保持悬停"状态：持续发送位置保持，防止 OFFBOARD 失联降落
    if (hold_active_) {
        double yaw = get_target_yaw_rad();
        send_position_target(
            target_pose_.pose.position.x,
            target_pose_.pose.position.y,
            target_pose_.pose.position.z,
            yaw
        );
        return;
    }

    // 逃逸模式处理
    if (escape_active_) {
        update_escape_trajectory();
        return;
    }

    // 自动起飞处理
    if (auto_takeoff_active_) {
        double target_height = auto_takeoff_height_->value();
        double current_height = current_pose_.pose.position.z;
        double current_yaw = get_current_yaw_rad();
        
        if (current_height >= target_height - 0.2) {
            // 到达目标高度，停止自动起飞
            auto_takeoff_active_ = false;
            // QMessageBox::information(this, "起飞完成", 
            //     QString("已到达目标高度 %1m，可以开始逃逸操作").arg(target_height));
        } else {
            // 继续上升
            send_velocity_target(0.0, 0.0, std::min(2.0, target_height - current_height), current_yaw);
        }
        return;
    }

    if (!goto_active_) return;

    const double tol = std::max(0.01, spec_pos_tolerance_->text().toDouble());
    const double timeout_s = std::max(1.0, spec_timeout_s_->text().toDouble());
    const double vxy_max = std::max(0.1, spec_cruise_xy_speed_->text().toDouble());
    const double vz_max  = std::max(0.1, spec_cruise_z_speed_->text().toDouble());

    // 当前与目标
    const double cx = current_pose_.pose.position.x;
    const double cy = current_pose_.pose.position.y;
    const double cz = current_pose_.pose.position.z;
    const double tx = target_pose_.pose.position.x;
    const double ty = target_pose_.pose.position.y;
    const double tz = target_pose_.pose.position.z;

    const double dx = tx - cx;
    const double dy = ty - cy;
    const double dz = tz - cz;

    const double dist_xy = std::hypot(dx, dy);
    const double dist_z  = std::abs(dz);

    // 目标偏航
    double yaw = get_target_yaw_rad();

    // 完成判据：进入容差，切换到"保持悬停"
    if (dist_xy <= tol && dist_z <= tol) {
        goto_active_ = false;
        hold_active_ = true;
        // QMessageBox::information(this, "到达", "已到达目标点，进入悬停保持");
        return;
    }

    // 超时
    if ((ros::Time::now() - goto_start_time_).toSec() > timeout_s) {
        goto_active_ = false;
        hold_active_ = false;
        QMessageBox::warning(this, "超时", "前往目标超时，已停止");
        return;
    }

    // 起步阶段：若高度过低，优先竖直上升
    if (cz < min_takeoff_alt_) {
        double vz_cmd = std::min(std::max(vz_max, 0.3), ascend_vz_cap_);
        send_velocity_target(0.0, 0.0, vz_cmd, yaw);
        return;
    }

    // 常规阶段：速度型引导靠近
    double ux = 0.0, uy = 0.0, uz = 0.0;
    if (dist_xy > 1e-6) {
        ux = dx / dist_xy;
        uy = dy / dist_xy;
    }
    uz = (dz > 0) ? 1.0 : -1.0;

    double vx = (dist_xy > tol) ? ux * vxy_max : 0.0;
    double vy = (dist_xy > tol) ? uy * vxy_max : 0.0;
    double vz = (dist_z  > tol) ? uz * vz_max  : 0.0;

    // 距离很近时减速接近
    const double slow_radius = std::max(0.5, 3.0 * tol);
    if (dist_xy < slow_radius) {
        double scale = std::min(std::max(dist_xy / slow_radius, 0.1), 1.0);
        vx *= scale;
        vy *= scale;
    }
    if (dist_z < slow_radius) {
        double scale = std::min(std::max(dist_z / slow_radius, 0.1), 1.0);
        vz *= scale;
    }

    send_velocity_target(vx, vy, vz, yaw);
}

// ===== 逃逸功能实现 =====

void DroneControlPanel::on_auto_takeoff_button_clicked()
{
    if (!check_preflight_conditions()) {
        return;
    }
    
    double target_height = auto_takeoff_height_->value();
    if (current_pose_.pose.position.z >= target_height - 0.5) {
        log_info(QString("无需起飞：当前高度已接近目标高度 %1m").arg(target_height));
        return;
    }
    
    if (!ensure_offboard_and_armed()) {
        log_error("切换到OFFBOARD模式或解锁失败");
        return;
    }
    
    auto_takeoff_active_ = true;
    goto_active_ = false;
    hold_active_ = false;
    escape_active_ = false;
    
    // 清除待发送通知
    pending_goto_complete_ = false;
    pending_takeoff_complete_ = false;
    pending_escape_complete_ = false;
    
    log_success(QString("开始自动起飞到 %1m 高度").arg(target_height));
}

void DroneControlPanel::on_escape_button_clicked()
{
    if (!check_preflight_conditions()) {
        return;
    }
    
    // 检查高度是否足够
    if (current_pose_.pose.position.z < 2.0) {
        log_error("高度不足：当前高度过低，请先自动起飞到安全高度(建议3m以上)");
        return;
    }
    
    if (!ensure_offboard_and_armed()) {
        log_error("切换到OFFBOARD模式或解锁失败");
        return;
    }
    
    // 记录逃逸起始状态
    escape_start_pose_ = current_pose_;
    escape_start_time_ = ros::Time::now();
    escape_progress_ = 0.0;
    current_escape_type_ = static_cast<EscapeType>(escape_type_combo_->currentData().toInt());
    
    // 激活逃逸模式
    escape_active_ = true;
    auto_takeoff_active_ = false;
    goto_active_ = false;
    hold_active_ = false;
    
    // 清除待发送通知
    pending_goto_complete_ = false;
    pending_takeoff_complete_ = false;
    pending_escape_complete_ = false;
    
    QString pattern_name = (current_escape_type_ == SNAKE_PATTERN) ? "蛇形" : "螺旋";
    log_success(QString("开始执行%1逃逸轨迹，持续时间: %2秒")
               .arg(pattern_name)
               .arg(escape_duration_->value()));
}

void DroneControlPanel::on_stop_escape_button_clicked()
{
    escape_active_ = false;
    auto_takeoff_active_ = false;
    goto_active_ = false;
    hold_active_ = true;  // 切换到悬停保持
    
    // 设置目标位置为当前位置
    target_pose_.pose.position = current_pose_.pose.position;
    target_pose_.pose.orientation = current_pose_.pose.orientation;
    
    // 清除待发送通知
    pending_goto_complete_ = false;
    pending_takeoff_complete_ = false;
    pending_escape_complete_ = false;
    
    log_info("已停止逃逸轨迹，进入悬停保持模式");
}

void DroneControlPanel::on_escape_type_changed()
{
    // 根据轨迹类型调整默认参数
    EscapeType type = static_cast<EscapeType>(escape_type_combo_->currentData().toInt());
    
    if (type == SNAKE_PATTERN) {
        escape_amplitude_->setValue(2.0);
        escape_frequency_->setValue(0.3);
        escape_speed_->setValue(3.0);
    } else if (type == SPIRAL_PATTERN) {
        escape_amplitude_->setValue(3.0);
        escape_frequency_->setValue(0.2);
        escape_speed_->setValue(2.5);
    }
}

void DroneControlPanel::update_escape_trajectory()
{
    if (!escape_active_) return;
    
    double elapsed = (ros::Time::now() - escape_start_time_).toSec();
    double duration = escape_duration_->value();
    
    // 检查超时，切换到悬停保持并标记通知
    if (elapsed >= duration) {
        escape_active_ = false;
        hold_active_ = true;
        // 设置目标位置为当前位置
        target_pose_.pose.position = current_pose_.pose.position;
        target_pose_.pose.orientation = current_pose_.pose.orientation;
        pending_escape_complete_ = true;
        return;
    }
    
    // 更新进度 (0-1)
    escape_progress_ = elapsed / duration;
    
    double target_x, target_y, target_z, target_yaw;
    
    if (current_escape_type_ == SNAKE_PATTERN) {
        calculate_snake_trajectory(escape_progress_, target_x, target_y, target_z, target_yaw);
    } else {
        calculate_spiral_trajectory(escape_progress_, target_x, target_y, target_z, target_yaw);
    }
    
    send_position_target(target_x, target_y, target_z, target_yaw);
}

void DroneControlPanel::calculate_snake_trajectory(double progress, double& x, double& y, double& z, double& yaw)
{
    double amplitude = escape_amplitude_->value();
    double frequency = escape_frequency_->value();
    double speed = escape_speed_->value();
    double climb_rate = escape_climb_rate_->value();
    
    // 起始位置
    double start_x = escape_start_pose_.pose.position.x;
    double start_y = escape_start_pose_.pose.position.y;
    double start_z = escape_start_pose_.pose.position.z;
    
    // 蛇形轨迹：在X方向前进，Y方向做正弦运动
    double distance = progress * speed * escape_duration_->value();
    
    x = start_x + distance;
    y = start_y + amplitude * std::sin(2.0 * M_PI * frequency * progress * escape_duration_->value());
    z = start_z + climb_rate * progress * escape_duration_->value();
    
    // 偏航角保持不变，使用起始偏航角
    const auto& q = escape_start_pose_.pose.orientation;
    yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

void DroneControlPanel::calculate_spiral_trajectory(double progress, double& x, double& y, double& z, double& yaw)
{
    double amplitude = escape_amplitude_->value();
    double frequency = escape_frequency_->value();
    double speed = escape_speed_->value();
    double climb_rate = escape_climb_rate_->value();
    
    // 起始位置
    double start_x = escape_start_pose_.pose.position.x;
    double start_y = escape_start_pose_.pose.position.y;
    double start_z = escape_start_pose_.pose.position.z;
    
    // 螺旋轨迹：半径逐渐增大的螺旋上升
    double angle = 2.0 * M_PI * frequency * progress * escape_duration_->value();
    double radius = amplitude * progress;  // 半径随时间增大
    
    x = start_x + radius * std::cos(angle);
    y = start_y + radius * std::sin(angle);
    z = start_z + climb_rate * progress * escape_duration_->value();
    
    // 偏航角保持不变，使用起始偏航角
    const auto& q = escape_start_pose_.pose.orientation;
    yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

// ===== RViz 面板存取 =====
void DroneControlPanel::load(const rviz::Config& config)
{
    rviz::Panel::load(config);
}

void DroneControlPanel::save(rviz::Config config) const
{
    rviz::Panel::save(config);
}

} // namespace drone_rviz_plugin
// ===== 轨迹清空功能 =====


// 注册插件
PLUGINLIB_EXPORT_CLASS(drone_rviz_plugin::DroneControlPanel, rviz::Panel)