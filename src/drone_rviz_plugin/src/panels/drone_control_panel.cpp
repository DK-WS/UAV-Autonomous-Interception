#include "drone_control_panel.h"
#include <pluginlib/class_list_macros.h>
#include <QMessageBox>

namespace drone_rviz_plugin
{

DroneControlPanel::DroneControlPanel(QWidget* parent)
    : rviz::Panel(parent)
{
    setup_ui();
    setup_ros();
    
    update_timer_ = new QTimer(this);
    connect(update_timer_, SIGNAL(timeout()), this, SLOT(update_status()));
    update_timer_->start(100);  // 10Hz更新频率
}

DroneControlPanel::~DroneControlPanel()
{
}

void DroneControlPanel::setup_ui()
{
    QVBoxLayout* main_layout = new QVBoxLayout;
    
    // 状态显示组
    QGroupBox* status_group = new QGroupBox("无人机状态");
    QVBoxLayout* status_layout = new QVBoxLayout;
    
    connection_status_ = new QLabel("连接状态: 未连接");
    flight_mode_ = new QLabel("飞行模式: 未知");
    armed_status_ = new QLabel("解锁状态: 未解锁");
    
    battery_bar_ = new QProgressBar();
    battery_bar_->setRange(0, 100);
    QLabel* battery_label = new QLabel("电池电量:");
    
    altitude_label_ = new QLabel("高度: 0.0 m");
    position_label_ = new QLabel("位置: (0.0, 0.0, 0.0)");
    
    status_layout->addWidget(connection_status_);
    status_layout->addWidget(flight_mode_);
    status_layout->addWidget(armed_status_);
    status_layout->addWidget(battery_label);
    status_layout->addWidget(battery_bar_);
    status_layout->addWidget(altitude_label_);
    status_layout->addWidget(position_label_);
    status_group->setLayout(status_layout);
    
    // 控制按钮组
    QGroupBox* control_group = new QGroupBox("飞行控制");
    QVBoxLayout* control_layout = new QVBoxLayout;
    
    // 解锁/锁定按钮
    QHBoxLayout* arm_layout = new QHBoxLayout;
    arm_button_ = new QPushButton("解锁");
    disarm_button_ = new QPushButton("锁定");
    arm_layout->addWidget(arm_button_);
    arm_layout->addWidget(disarm_button_);
    
    // 起飞高度设置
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
    
    control_layout->addLayout(arm_layout);
    control_layout->addLayout(takeoff_layout);
    control_layout->addWidget(land_button_);
    control_layout->addWidget(offboard_button_);
    control_layout->addWidget(mission_button_);
    control_group->setLayout(control_layout);
    
    main_layout->addWidget(status_group);
    main_layout->addWidget(control_group);
    main_layout->addStretch();
    
    setLayout(main_layout);
    
    // 连接信号槽
    connect(arm_button_, SIGNAL(clicked()), this, SLOT(on_arm_button_clicked()));
    connect(disarm_button_, SIGNAL(clicked()), this, SLOT(on_disarm_button_clicked()));
    connect(takeoff_button_, SIGNAL(clicked()), this, SLOT(on_takeoff_button_clicked()));
    connect(land_button_, SIGNAL(clicked()), this, SLOT(on_land_button_clicked()));
    connect(offboard_button_, SIGNAL(clicked()), this, SLOT(on_offboard_button_clicked()));
    connect(mission_button_, SIGNAL(clicked()), this, SLOT(on_mission_button_clicked()));
}

void DroneControlPanel::setup_ros()
{
    // 等待服务
    arming_client_ = nh_.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
    takeoff_client_ = nh_.serviceClient<mavros_msgs::CommandTOL>("mavros/cmd/takeoff");
    land_client_ = nh_.serviceClient<mavros_msgs::CommandTOL>("mavros/cmd/land");
    set_mode_client_ = nh_.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");
    
    // 订阅者
    state_sub_ = nh_.subscribe("mavros/state", 10, &DroneControlPanel::state_callback, this);
    battery_sub_ = nh_.subscribe("mavros/battery", 10, &DroneControlPanel::battery_callback, this);
    pose_sub_ = nh_.subscribe("mavros/local_position/pose", 10, &DroneControlPanel::pose_callback, this);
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

void DroneControlPanel::update_status()
{
    // 更新连接状态
    if (current_state_.connected) {
        connection_status_->setText("连接状态: 已连接");
        connection_status_->setStyleSheet("color: green");
    } else {
        connection_status_->setText("连接状态: 未连接");
        connection_status_->setStyleSheet("color: red");
    }
    
    // 更新飞行模式
    flight_mode_->setText(QString("飞行模式: %1").arg(QString::fromStdString(current_state_.mode)));
    
    // 更新解锁状态
    if (current_state_.armed) {
        armed_status_->setText("解锁状态: 已解锁");
        armed_status_->setStyleSheet("color: green");
    } else {
        armed_status_->setText("解锁状态: 未解锁");
        armed_status_->setStyleSheet("color: red");
    }
    
    // 更新电池电量
    if (battery_state_.percentage > 0) {
        int percentage = static_cast<int>(battery_state_.percentage * 100);
        battery_bar_->setValue(percentage);
        if (percentage > 30) {
            battery_bar_->setStyleSheet("");
        } else if (percentage > 15) {
            battery_bar_->setStyleSheet("QProgressBar::chunk { background-color: orange; }");
        } else {
            battery_bar_->setStyleSheet("QProgressBar::chunk { background-color: red; }");
        }
    }
    
    // 更新位置信息
    altitude_label_->setText(QString("高度: %1 m").arg(current_pose_.pose.position.z, 0, 'f', 2));
    position_label_->setText(QString("位置: (%1, %2, %3)")
                            .arg(current_pose_.pose.position.x, 0, 'f', 2)
                            .arg(current_pose_.pose.position.y, 0, 'f', 2)
                            .arg(current_pose_.pose.position.z, 0, 'f', 2));
}

void DroneControlPanel::on_arm_button_clicked()
{
    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;
    
    if (arming_client_.call(arm_cmd) && arm_cmd.response.success) {
        QMessageBox::information(this, "成功", "无人机解锁成功");
    } else {
        QMessageBox::warning(this, "失败", "无人机解锁失败");
    }
}

void DroneControlPanel::on_disarm_button_clicked()
{
    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = false;
    
    if (arming_client_.call(arm_cmd) && arm_cmd.response.success) {
        QMessageBox::information(this, "成功", "无人机锁定成功");
    } else {
        QMessageBox::warning(this, "失败", "无人机锁定失败");
    }
}

void DroneControlPanel::on_takeoff_button_clicked()
{
    mavros_msgs::CommandTOL takeoff_cmd;
    takeoff_cmd.request.altitude = takeoff_altitude_->text().toFloat();
    
    if (takeoff_client_.call(takeoff_cmd) && takeoff_cmd.response.success) {
        QMessageBox::information(this, "成功", "起飞命令发送成功");
    } else {
        QMessageBox::warning(this, "失败", "起飞命令发送失败");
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
