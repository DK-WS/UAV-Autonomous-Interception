#include "drone_control_panel.h"
#include <pluginlib/class_list_macros.h>
#include <QMessageBox>
#include <algorithm>

namespace drone_rviz_plugin
{

DroneControlPanel::DroneControlPanel(QWidget* parent)
    : rviz::Panel(parent)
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
    reset_world_button_->setStyleSheet("QPushButton { background-color: #ff6b6b; color: white; font-weight: bold; }");
    reset_ekf_button_->setStyleSheet("QPushButton { background-color: #4ecdc4; color: white; font-weight: bold; }");
    sim_layout->addWidget(reset_world_button_);
    sim_layout->addWidget(reset_ekf_button_);

    QHBoxLayout* arm_layout = new QHBoxLayout;
    arm_button_ = new QPushButton("解锁");
    disarm_button_ = new QPushButton("锁定");
    arm_button_->setStyleSheet("QPushButton { background-color: #51cf66; color: white; font-weight: bold; }");
    disarm_button_->setStyleSheet("QPushButton { background-color: #ff8787; color: white; font-weight: bold; }");
    arm_layout->addWidget(arm_button_);
    arm_layout->addWidget(disarm_button_);

    QHBoxLayout* takeoff_layout = new QHBoxLayout;
    QLabel* altitude_label = new QLabel("起飞高度(m):");
    takeoff_altitude_ = new QLineEdit("2.0");
    takeoff_altitude_->setMaximumWidth(60);
    takeoff_button_ = new QPushButton("起飞");
    takeoff_layout->addWidget(altitude_label);
    takeoff_layout->addWidget(takeoff_altitude_);
    takeoff_layout->addWidget(takeoff_button_);

    land_button_ = new QPushButton("降落");
    offboard_button_ = new QPushButton("OFFBOARD模式");
    mission_button_ = new QPushButton("任务模式");

    control_layout->addLayout(sim_layout);
    control_layout->addLayout(arm_layout);
    control_layout->addLayout(takeoff_layout);
    control_layout->addWidget(land_button_);
    control_layout->addWidget(offboard_button_);
    control_layout->addWidget(mission_button_);
    control_group->setLayout(control_layout);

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

    // ===== 统一加入主布局并设置 =====
    main_layout->addWidget(status_group);
    main_layout->addWidget(control_group);
    main_layout->addWidget(spec_group);
    main_layout->addWidget(goto_group);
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
}

void DroneControlPanel::setup_ros()
{
    // 服务客户端
    arming_client_  = nh_.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
    takeoff_client_ = nh_.serviceClient<mavros_msgs::CommandTOL>("mavros/cmd/takeoff");
    land_client_    = nh_.serviceClient<mavros_msgs::CommandTOL>("mavros/cmd/land");
    set_mode_client_= nh_.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");
    reset_world_client_ = nh_.serviceClient<std_srvs::Empty>("/gazebo/reset_world");

    // 订阅者
    state_sub_   = nh_.subscribe("mavros/state", 10, &DroneControlPanel::state_callback, this);
    battery_sub_ = nh_.subscribe("mavros/battery", 10, &DroneControlPanel::battery_callback, this);
    pose_sub_    = nh_.subscribe("mavros/local_position/pose", 10, &DroneControlPanel::pose_callback, this);
    ekf_status_sub_ = nh_.subscribe("mavros/estimator_status", 10, &DroneControlPanel::ekf_status_callback, this);

    // setpoint_raw/local 发布器（PX4 内部控制器）
    raw_sp_pub_ = nh_.advertise<mavros_msgs::PositionTarget>("mavros/setpoint_raw/local", 10);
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
}

void DroneControlPanel::ekf_status_callback(const mavros_msgs::EstimatorStatus::ConstPtr& msg)
{
    ekf_status_ = *msg;
}

bool DroneControlPanel::check_preflight_conditions()
{
    // 检查连接状态
    if (!current_state_.connected) {
        QMessageBox::warning(this, "预检查失败", "FCU未连接，请检查MAVROS连接状态");
        return false;
    }
    
    // 检查是否还在等待EKF收敛
    if (waiting_for_ekf_) {
        // 优先检查EKF实际状态，如果已经收敛就取消等待
        if (check_ekf_ready_silent()) {
            waiting_for_ekf_ = false;
            QMessageBox::information(this, "EKF已收敛", "EKF状态正常，可以继续操作");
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
                    QMessageBox::information(this, "跳过等待", "已跳过EKF等待，请谨慎操作");
                } else {
                    return false;
                }
            } else {
                waiting_for_ekf_ = false;
            }
        }
    }
    
    // 检查电池状态
    if (battery_state_.percentage > 0 && battery_state_.percentage < 0.15) {
        QMessageBox::warning(this, "预检查失败", "电池电量过低(<15%)，请更换电池");
        return false;
    }
    
    // 检查位置估计是否有效
    ros::Time now = ros::Time::now();
    if ((now - current_pose_.header.stamp).toSec() > 2.0) {
        QMessageBox::warning(this, "预检查失败", 
            "位置估计数据过旧或无效\n请检查：\n1. 传感器连接\n2. EKF状态\n3. 重置EKF原点");
        return false;
    }
    
    // 检查高度是否合理（避免异常值）
    if (std::abs(current_pose_.pose.position.z) > 100.0) {
        QMessageBox::warning(this, "预检查失败", 
            "高度估计异常，请重新校准或重置EKF原点");
        return false;
    }
    
    // 检查EKF状态
    if (!check_ekf_ready()) {
        return false;
    }
    
    return true;
}

bool DroneControlPanel::check_ekf_ready()
{
    // 检查关键的EKF标志位
    if (!ekf_status_.attitude_status_flag) {
        QMessageBox::warning(this, "EKF未就绪", "姿态估计未收敛，请等待或重新校准IMU");
        return false;
    }
    
    if (!ekf_status_.velocity_horiz_status_flag) {
        QMessageBox::warning(this, "EKF未就绪", "水平速度估计未收敛，请等待或检查位置传感器");
        return false;
    }
    
    if (!ekf_status_.pos_horiz_rel_status_flag) {
        QMessageBox::warning(this, "EKF未就绪", "水平位置估计未收敛，请等待或重置EKF原点");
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
    
    // 最终确认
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
        return;
    }
    
    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;
    if (arming_client_.call(arm_cmd) && arm_cmd.response.success) {
        QMessageBox::information(this, "成功", "无人机解锁成功");
    } else {
        QMessageBox::warning(this, "失败", 
            "无人机解锁失败\n\n可能原因：\n"
            "1. EKF状态未收敛\n"
            "2. 传感器校准异常\n"
            "3. 安全检查未通过\n"
            "4. 电池电量过低\n\n"
            "建议：重置EKF原点或重新校准传感器");
    }
}

void DroneControlPanel::on_disarm_button_clicked()
{
    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = false;
    if (arming_client_.call(arm_cmd) && arm_cmd.response.success) {
        QMessageBox::information(this, "成功", "无人机锁定成功");
    } else {
        QMessageBox::warning(this, "失败", "无人机锁定失败（可能正在飞行中）");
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
        QMessageBox::information(this, "成功", "起飞命令发送成功");
    } else {
        QMessageBox::warning(this, "失败", "起飞命令发送失败，请检查解锁状态和EKF");
    }
}

void DroneControlPanel::on_land_button_clicked()
{
    mavros_msgs::CommandTOL land_cmd;
    if (land_client_.call(land_cmd) && land_cmd.response.success) {
        QMessageBox::information(this, "成功", "降落命令发送成功");
    } else {
        QMessageBox::warning(this, "失败", "降落命令发送失败");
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
        QMessageBox::information(this, "成功", "切换到OFFBOARD模式成功");
    } else {
        QMessageBox::warning(this, "失败", "切换到OFFBOARD模式失败");
    }
}

void DroneControlPanel::on_mission_button_clicked()
{
    mavros_msgs::SetMode mode_cmd;
    mode_cmd.request.custom_mode = "AUTO.MISSION";
    if (set_mode_client_.call(mode_cmd) && mode_cmd.response.mode_sent) {
        QMessageBox::information(this, "成功", "切换到任务模式成功");
    } else {
        QMessageBox::warning(this, "失败", "切换到任务模式失败");
    }
}

void DroneControlPanel::on_reset_world_button_clicked()
{
    // 安全检查：确保无人机已经降落和锁定
    if (current_state_.armed) {
        QMessageBox::warning(this, "操作被拒绝", 
            "请先降落并锁定无人机再复位世界！\n\n"
            "安全流程：\n"
            "1. 降落无人机\n"
            "2. 等待自动锁定\n"
            "3. 复位仿真世界");
        return;
    }
    
    QMessageBox::StandardButton reply = QMessageBox::warning(
        this, "确认复位", 
        "即将复位Gazebo仿真世界！\n\n"
        "这将：\n"
        "• 重置所有物体位置\n"
        "• 清除物理状态\n"
        "• 可能需要等待EKF重新收敛\n\n"
        "确定要继续吗？",
        QMessageBox::Yes | QMessageBox::No
    );
    
    if (reply != QMessageBox::Yes) {
        return;
    }
    
    std_srvs::Empty srv;
    if (reset_world_client_.call(srv)) {
        // 设置等待状态，但允许通过EKF状态检查提前结束
        waiting_for_ekf_ = true;
        reset_time_ = ros::Time::now();
        
        QMessageBox::information(this, "复位成功", 
            "Gazebo仿真世界已复位！\n\n"
            "系统将监控EKF状态，收敛后自动解除限制\n"
            "如果QGC显示ready to fly，解锁时可选择跳过等待");
        
        // 停止所有自动控制
        goto_active_ = false;
        hold_active_ = false;
        
    } else {
        QMessageBox::critical(this, "复位失败", 
            "无法复位仿真世界！\n\n"
            "请检查：\n"
            "• Gazebo是否正在运行\n"
            "• ROS服务连接状态");
    }
}

void DroneControlPanel::on_reset_ekf_button_clicked()
{
    if (current_state_.armed) {
        QMessageBox::warning(this, "操作被拒绝", 
            "请先降落并锁定无人机再重置EKF原点！");
        return;
    }
    
    QMessageBox::information(this, "重置EKF", 
        "EKF原点重置功能\n\n"
        "在PX4中，可通过以下方式重置：\n"
        "1. 重新启动PX4 SITL\n"
        "2. QGroundControl中重新校准传感器\n"
        "3. 使用命令: param set EKF2_REQ_HDRIFT 0.5\n\n"
        "本面板将标记等待状态以确保安全");
        
    // 设置等待状态，即使没有实际重置EKF
    waiting_for_ekf_ = true;
    reset_time_ = ros::Time::now();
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
        QMessageBox::warning(this, "模式切换失败", "无法切换到OFFBOARD模式");
        return false;
    }

    if (!current_state_.armed) {
        mavros_msgs::CommandBool arm_cmd; 
        arm_cmd.request.value = true;
        if (!(arming_client_.call(arm_cmd) && arm_cmd.response.success)) {
            QMessageBox::warning(this, "解锁失败", "无法解锁，请检查EKF状态");
            return false;
        }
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
        QMessageBox::warning(this, "输入错误", "请输入有效的目标坐标与偏航角度");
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
        QMessageBox::warning(this, "失败", "切换 OFFBOARD 或解锁失败");
        return;
    }

    goto_active_ = true;
    hold_active_ = false;
    goto_start_time_ = ros::Time::now();

    QMessageBox::information(this, "开始", "已开始飞往目标点");
}

void DroneControlPanel::on_stop_goto_button_clicked()
{
    goto_active_ = false;
    hold_active_ = false;
    QMessageBox::information(this, "停止", "已停止自动导航");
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
        QMessageBox::information(this, "到达", "已到达目标点，进入悬停保持");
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

// 注册插件
PLUGINLIB_EXPORT_CLASS(drone_rviz_plugin::DroneControlPanel, rviz::Panel)