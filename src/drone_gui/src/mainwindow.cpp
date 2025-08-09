#include "mainwindow.h"
#include <QApplication>
#include <QMessageBox>
#include <QDateTime>
#include <QHeaderView>
#include <cmath>

// RosWorker实现
RosWorker::RosWorker() : nh_("~") {
}

RosWorker::~RosWorker() {
    if (ros::isInitialized()) {
        ros::shutdown();
    }
}

void RosWorker::doWork() {
    // 初始化订阅者
    pose_sub_ = nh_.subscribe("/mavros/local_position/pose", 10, &RosWorker::poseCallback, this);
    vel_sub_ = nh_.subscribe("/mavros/local_position/velocity_local", 10, &RosWorker::velocityCallback, this);
    battery_sub_ = nh_.subscribe("/mavros/battery", 10, &RosWorker::batteryCallback, this);
    state_sub_ = nh_.subscribe("/mavros/state", 10, &RosWorker::stateCallback, this);
    
    // 初始化发布者
    setpoint_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/mavros/setpoint_position/local", 10);
    
    // 初始化服务客户端
    arming_client_ = nh_.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
    set_mode_client_ = nh_.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
    takeoff_client_ = nh_.serviceClient<mavros_msgs::CommandTOL>("/mavros/cmd/takeoff");
    land_client_ = nh_.serviceClient<mavros_msgs::CommandTOL>("/mavros/cmd/land");
    
    // ROS事件循环
    ros::Rate rate(20); // 20Hz
    while (ros::ok()) {
        ros::spinOnce();
        rate.sleep();
    }
}

void RosWorker::poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    QMutexLocker locker(&mutex_);
    
    double x = msg->pose.position.x;
    double y = msg->pose.position.y;
    double z = msg->pose.position.z;
    
    double qx = msg->pose.orientation.x;
    double qy = msg->pose.orientation.y;
    double qz = msg->pose.orientation.z;
    double qw = msg->pose.orientation.w;
    
    // 转换四元数为欧拉角
    double roll = atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy));
    double pitch = asin(2.0 * (qw * qy - qz * qx));
    double yaw = atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
    
    emit poseReceived(x, y, z, roll, pitch, yaw);
}

void RosWorker::velocityCallback(const geometry_msgs::Twist::ConstPtr& msg) {
    QMutexLocker locker(&mutex_);
    emit velocityReceived(msg->linear.x, msg->linear.y, msg->linear.z);
}

void RosWorker::batteryCallback(const sensor_msgs::BatteryState::ConstPtr& msg) {
    QMutexLocker locker(&mutex_);
    double voltage = msg->voltage;
    double percentage = msg->percentage * 100.0;
    emit batteryReceived(voltage, percentage);
}

void RosWorker::stateCallback(const mavros_msgs::State::ConstPtr& msg) {
    QMutexLocker locker(&mutex_);
    emit stateReceived(msg->connected, msg->armed, QString::fromStdString(msg->mode));
}

void RosWorker::publishSetpoint(double x, double y, double z, double yaw) {
    geometry_msgs::PoseStamped pose;
    pose.header.stamp = ros::Time::now();
    pose.header.frame_id = "map";
    
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = z;
    
    // 将yaw转换为四元数
    double cy = cos(yaw * 0.5);
    double sy = sin(yaw * 0.5);
    double cp = cos(0 * 0.5);
    double sp = sin(0 * 0.5);
    double cr = cos(0 * 0.5);
    double sr = sin(0 * 0.5);
    
    pose.pose.orientation.w = cr * cp * cy + sr * sp * sy;
    pose.pose.orientation.x = sr * cp * cy - cr * sp * sy;
    pose.pose.orientation.y = cr * sp * cy + sr * cp * sy;
    pose.pose.orientation.z = cr * cp * sy - sr * sp * cy;
    
    setpoint_pub_.publish(pose);
}

void RosWorker::armDisarm(bool arm) {
    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = arm;
    
    if (arming_client_.call(arm_cmd)) {
        if (arm_cmd.response.success) {
            ROS_INFO("Vehicle %s successfully", arm ? "armed" : "disarmed");
        } else {
            ROS_ERROR("Failed to %s vehicle", arm ? "arm" : "disarm");
        }
    } else {
        ROS_ERROR("Failed to call arming service");
    }
}

void RosWorker::setMode(const QString& mode) {
    mavros_msgs::SetMode offb_set_mode;
    offb_set_mode.request.custom_mode = mode.toStdString();
    
    if (set_mode_client_.call(offb_set_mode)) {
        if (offb_set_mode.response.mode_sent) {
            ROS_INFO("Mode changed to %s", mode.toStdString().c_str());
        } else {
            ROS_ERROR("Failed to change mode to %s", mode.toStdString().c_str());
        }
    } else {
        ROS_ERROR("Failed to call set_mode service");
    }
}

void RosWorker::takeoff(double altitude) {
    mavros_msgs::CommandTOL takeoff_cmd;
    takeoff_cmd.request.altitude = altitude;
    
    if (takeoff_client_.call(takeoff_cmd)) {
        if (takeoff_cmd.response.success) {
            ROS_INFO("Takeoff command sent successfully");
        } else {
            ROS_ERROR("Takeoff command failed");
        }
    } else {
        ROS_ERROR("Failed to call takeoff service");
    }
}

void RosWorker::land() {
    mavros_msgs::CommandTOL land_cmd;
    land_cmd.request.altitude = 0;
    
    if (land_client_.call(land_cmd)) {
        if (land_cmd.response.success) {
            ROS_INFO("Land command sent successfully");
        } else {
            ROS_ERROR("Land command failed");
        }
    } else {
        ROS_ERROR("Failed to call land service");
    }
}

double RosWorker::quaternionToYaw(double x, double y, double z, double w) {
    return atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

// MainWindow实现
MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
    , centralWidget_(nullptr)
    , rosThread_(nullptr)
    , rosWorker_(nullptr)
    , connected_(false)
    , armed_(false)
    , currentMode_("MANUAL")
    , currentX_(0), currentY_(0), currentZ_(0)
    , currentRoll_(0), currentPitch_(0), currentYaw_(0)
    , currentVx_(0), currentVy_(0), currentVz_(0)
    , batteryVoltage_(0), batteryPercentage_(0)
    , currentWaypointIndex_(0)
    , missionActive_(false)
    , waypointTolerance_(0.5)
{
    setupUI();
    setupRosWorker();
    
    // 设置任务定时器
    missionTimer_ = new QTimer(this);
    connect(missionTimer_, &QTimer::timeout, this, &MainWindow::updateMission);
    missionTimer_->setInterval(100); // 100ms
}

MainWindow::~MainWindow()
{
    if (rosThread_) {
        rosThread_->quit();
        rosThread_->wait();
        delete rosThread_;
    }
}

void MainWindow::setupUI() {
    centralWidget_ = new QWidget(this);
    setCentralWidget(centralWidget_);
    
    mainLayout_ = new QVBoxLayout(centralWidget_);
    
    // 创建顶部水平布局
    QHBoxLayout* topLayout = new QHBoxLayout();
    
    // 状态显示区域
    statusGroup_ = new QGroupBox("无人机状态", this);
    QGridLayout* statusLayout = new QGridLayout(statusGroup_);
    
    connectionLabel_ = new QLabel("连接状态: 未连接", this);
    positionLabel_ = new QLabel("位置: X=0.0, Y=0.0, Z=0.0", this);
    velocityLabel_ = new QLabel("速度: Vx=0.0, Vy=0.0, Vz=0.0", this);
    batteryLabel_ = new QLabel("电池: 0.0V", this);
    flightModeLabel_ = new QLabel("飞行模式: MANUAL", this);
    armedLabel_ = new QLabel("解锁状态: 未解锁", this);
    batteryBar_ = new QProgressBar(this);
    batteryBar_->setRange(0, 100);
    
    statusLayout->addWidget(connectionLabel_, 0, 0);
    statusLayout->addWidget(positionLabel_, 1, 0);
    statusLayout->addWidget(velocityLabel_, 2, 0);
    statusLayout->addWidget(batteryLabel_, 0, 1);
    statusLayout->addWidget(batteryBar_, 1, 1);
    statusLayout->addWidget(flightModeLabel_, 2, 1);
    statusLayout->addWidget(armedLabel_, 3, 0);
    
    // 控制区域
    controlGroup_ = new QGroupBox("基本控制", this);
    QGridLayout* controlLayout = new QGridLayout(controlGroup_);
    
    connectBtn_ = new QPushButton("连接", this);
    armBtn_ = new QPushButton("解锁", this);
    takeoffBtn_ = new QPushButton("起飞", this);
    landBtn_ = new QPushButton("降落", this);
    modeCombo_ = new QComboBox(this);
    modeCombo_->addItems({"MANUAL", "STABILIZE", "GUIDED", "AUTO", "LOITER", "RTL"});
    setModeBtn_ = new QPushButton("设置模式", this);
    takeoffAltSpin_ = new QDoubleSpinBox(this);
    takeoffAltSpin_->setRange(0.1, 50.0);
    takeoffAltSpin_->setValue(2.0);
    takeoffAltSpin_->setSuffix(" m");
    
    controlLayout->addWidget(connectBtn_, 0, 0);
    controlLayout->addWidget(armBtn_, 0, 1);
    controlLayout->addWidget(takeoffBtn_, 1, 0);
    controlLayout->addWidget(landBtn_, 1, 1);
    controlLayout->addWidget(new QLabel("起飞高度:"), 2, 0);
    controlLayout->addWidget(takeoffAltSpin_, 2, 1);
    controlLayout->addWidget(modeCombo_, 3, 0);
    controlLayout->addWidget(setModeBtn_, 3, 1);
    
    topLayout->addWidget(statusGroup_);
    topLayout->addWidget(controlGroup_);
    
    // 手动控制区域
    manualGroup_ = new QGroupBox("手动控制", this);
    QGridLayout* manualLayout = new QGridLayout(manualGroup_);
    
    targetXSpin_ = new QDoubleSpinBox(this);
    targetXSpin_->setRange(-100.0, 100.0);
    targetXSpin_->setSuffix(" m");
    targetYSpin_ = new QDoubleSpinBox(this);
    targetYSpin_->setRange(-100.0, 100.0);
    targetYSpin_->setSuffix(" m");
    targetZSpin_ = new QDoubleSpinBox(this);
    targetZSpin_->setRange(0.1, 50.0);
    targetZSpin_->setValue(2.0);
    targetZSpin_->setSuffix(" m");
    targetYawSpin_ = new QDoubleSpinBox(this);
    targetYawSpin_->setRange(-3.14, 3.14);
    targetYawSpin_->setSuffix(" rad");
    goToBtn_ = new QPushButton("飞往目标点", this);
    
    manualLayout->addWidget(new QLabel("目标X:"), 0, 0);
    manualLayout->addWidget(targetXSpin_, 0, 1);
    manualLayout->addWidget(new QLabel("目标Y:"), 0, 2);
    manualLayout->addWidget(targetYSpin_, 0, 3);
    manualLayout->addWidget(new QLabel("目标Z:"), 1, 0);
    manualLayout->addWidget(targetZSpin_, 1, 1);
    manualLayout->addWidget(new QLabel("目标Yaw:"), 1, 2);
    manualLayout->addWidget(targetYawSpin_, 1, 3);
    manualLayout->addWidget(goToBtn_, 2, 0, 1, 4);
    
    // 任务规划区域
    missionGroup_ = new QGroupBox("任务规划", this);
    QVBoxLayout* missionLayout = new QVBoxLayout(missionGroup_);
    
    waypointTable_ = new QTableWidget(0, 5, this);
    waypointTable_->setHorizontalHeaderLabels({"X (m)", "Y (m)", "Z (m)", "Yaw (rad)", "Speed (m/s)"});
    waypointTable_->horizontalHeader()->setStretchLastSection(true);
    
    QHBoxLayout* missionBtnLayout = new QHBoxLayout();
    addWaypointBtn_ = new QPushButton("添加航点", this);
    removeWaypointBtn_ = new QPushButton("删除航点", this);
    startMissionBtn_ = new QPushButton("开始任务", this);
    stopMissionBtn_ = new QPushButton("停止任务", this);
    clearWaypointsBtn_ = new QPushButton("清空航点", this);
    loopMissionCheck_ = new QCheckBox("循环任务", this);
    
    missionBtnLayout->addWidget(addWaypointBtn_);
    missionBtnLayout->addWidget(removeWaypointBtn_);
    missionBtnLayout->addWidget(startMissionBtn_);
    missionBtnLayout->addWidget(stopMissionBtn_);
    missionBtnLayout->addWidget(clearWaypointsBtn_);
    missionBtnLayout->addWidget(loopMissionCheck_);
    
    missionLayout->addWidget(waypointTable_);
    missionLayout->addLayout(missionBtnLayout);
    
    // 日志区域
    logGroup_ = new QGroupBox("日志", this);
    QVBoxLayout* logLayout = new QVBoxLayout(logGroup_);
    logText_ = new QTextEdit(this);
    logText_->setMaximumHeight(150);
    logLayout->addWidget(logText_);
    
    // 添加到主布局
    mainLayout_->addLayout(topLayout);
    mainLayout_->addWidget(manualGroup_);
    mainLayout_->addWidget(missionGroup_);
    mainLayout_->addWidget(logGroup_);
    
    // 连接信号和槽
    connect(connectBtn_, &QPushButton::clicked, this, &MainWindow::onConnectClicked);
    connect(armBtn_, &QPushButton::clicked, this, &MainWindow::onArmClicked);
    connect(takeoffBtn_, &QPushButton::clicked, this, &MainWindow::onTakeoffClicked);
    connect(landBtn_, &QPushButton::clicked, this, &MainWindow::onLandClicked);
    connect(setModeBtn_, &QPushButton::clicked, this, &MainWindow::onSetModeClicked);
    connect(goToBtn_, &QPushButton::clicked, this, &MainWindow::onGoToClicked);
    connect(addWaypointBtn_, &QPushButton::clicked, this, &MainWindow::onAddWaypointClicked);
    connect(removeWaypointBtn_, &QPushButton::clicked, this, &MainWindow::onRemoveWaypointClicked);
    connect(startMissionBtn_, &QPushButton::clicked, this, &MainWindow::onStartMissionClicked);
    connect(stopMissionBtn_, &QPushButton::clicked, this, &MainWindow::onStopMissionClicked);
    connect(clearWaypointsBtn_, &QPushButton::clicked, this, &MainWindow::onClearWaypointsClicked);
    
    // 修复：使用cellChanged信号而不是itemChanged
    connect(waypointTable_, &QTableWidget::cellChanged, this, &MainWindow::onWaypointTableItemChanged);
    
    setWindowTitle("无人机控制上位机");
    resize(1200, 800);
}

void MainWindow::setupRosWorker() {
    rosThread_ = new QThread(this);
    rosWorker_ = new RosWorker();
    rosWorker_->moveToThread(rosThread_);
    
    connect(rosThread_, &QThread::started, rosWorker_, &RosWorker::doWork);
    connect(rosWorker_, &RosWorker::poseReceived, this, &MainWindow::onPoseReceived);
    connect(rosWorker_, &RosWorker::velocityReceived, this, &MainWindow::onVelocityReceived);
    connect(rosWorker_, &RosWorker::batteryReceived, this, &MainWindow::onBatteryReceived);
    connect(rosWorker_, &RosWorker::stateReceived, this, &MainWindow::onStateReceived);
    
    rosThread_->start();
}

void MainWindow::onPoseReceived(double x, double y, double z, double roll, double pitch, double yaw) {
    currentX_ = x;
    currentY_ = y;
    currentZ_ = z;
    currentRoll_ = roll;
    currentPitch_ = pitch;
    currentYaw_ = yaw;
    
    positionLabel_->setText(QString("位置: X=%1, Y=%2, Z=%3").arg(QString::number(x, 'f', 2)).arg(QString::number(y, 'f', 2)).arg(QString::number(z, 'f', 2)));
}

void MainWindow::onVelocityReceived(double vx, double vy, double vz) {
    currentVx_ = vx;
    currentVy_ = vy;
    currentVz_ = vz;
    
    velocityLabel_->setText(QString("速度: Vx=%1, Vy=%2, Vz=%3").arg(QString::number(vx, 'f', 2)).arg(QString::number(vy, 'f', 2)).arg(QString::number(vz, 'f', 2)));
}

void MainWindow::onBatteryReceived(double voltage, double percentage) {
    batteryVoltage_ = voltage;
    batteryPercentage_ = percentage;
    
    batteryLabel_->setText(QString("电池: %1V").arg(QString::number(voltage, 'f', 2)));
    batteryBar_->setValue(static_cast<int>(percentage));
}

void MainWindow::onStateReceived(bool connected, bool armed, QString mode) {
    connected_ = connected;
    armed_ = armed;
    currentMode_ = mode;
    
    connectionLabel_->setText(QString("连接状态: %1").arg(connected ? "已连接" : "未连接"));
    armedLabel_->setText(QString("解锁状态: %1").arg(armed ? "已解锁" : "未解锁"));
    flightModeLabel_->setText(QString("飞行模式: %1").arg(mode));
    
    // 更新按钮状态
    armBtn_->setText(armed ? "锁定" : "解锁");
    armBtn_->setEnabled(connected);
    takeoffBtn_->setEnabled(connected && armed);
    landBtn_->setEnabled(connected && armed);
    goToBtn_->setEnabled(connected && armed);
    startMissionBtn_->setEnabled(connected && armed && !missionActive_);
    stopMissionBtn_->setEnabled(missionActive_);
}

void MainWindow::onConnectClicked() {
    logText_->append(QString("[%1] 尝试连接到ROS...").arg(QDateTime::currentDateTime().toString()));
}

void MainWindow::onArmClicked() {
    if (rosWorker_) {
        QMetaObject::invokeMethod(rosWorker_, "armDisarm", Qt::QueuedConnection, Q_ARG(bool, !armed_));
        logText_->append(QString("[%1] %2命令已发送").arg(QDateTime::currentDateTime().toString()).arg(armed_ ? "锁定" : "解锁"));
    }
}

void MainWindow::onTakeoffClicked() {
    if (rosWorker_) {
        double altitude = takeoffAltSpin_->value();
        QMetaObject::invokeMethod(rosWorker_, "takeoff", Qt::QueuedConnection, Q_ARG(double, altitude));
        logText_->append(QString("[%1] 起飞命令已发送，目标高度: %.2f m").arg(QDateTime::currentDateTime().toString()).arg(altitude));
    }
}

void MainWindow::onLandClicked() {
    if (rosWorker_) {
        QMetaObject::invokeMethod(rosWorker_, "land", Qt::QueuedConnection);
        logText_->append(QString("[%1] 降落命令已发送").arg(QDateTime::currentDateTime().toString()));
    }
}

void MainWindow::onSetModeClicked() {
    if (rosWorker_) {
        QString mode = modeCombo_->currentText();
        QMetaObject::invokeMethod(rosWorker_, "setMode", Qt::QueuedConnection, Q_ARG(QString, mode));
        logText_->append(QString("[%1] 设置飞行模式为: %2").arg(QDateTime::currentDateTime().toString()).arg(mode));
    }
}

void MainWindow::onGoToClicked() {
    if (rosWorker_) {
        double x = targetXSpin_->value();
        double y = targetYSpin_->value();
        double z = targetZSpin_->value();
        double yaw = targetYawSpin_->value();
        
        QMetaObject::invokeMethod(rosWorker_, "publishSetpoint", Qt::QueuedConnection, 
                                  Q_ARG(double, x), Q_ARG(double, y), Q_ARG(double, z), Q_ARG(double, yaw));
        logText_->append(QString("[%1] 飞往目标点: X=%.2f, Y=%.2f, Z=%.2f, Yaw=%.2f")
                         .arg(QDateTime::currentDateTime().toString()).arg(x).arg(y).arg(z).arg(yaw));
    }
}

void MainWindow::onAddWaypointClicked() {
    WayPoint wp(targetXSpin_->value(), targetYSpin_->value(), targetZSpin_->value(), 
                targetYawSpin_->value(), 1.0);
    addWaypoint(wp);
    logText_->append(QString("[%1] 添加航点: X=%.2f, Y=%.2f, Z=%.2f")
                     .arg(QDateTime::currentDateTime().toString()).arg(wp.x).arg(wp.y).arg(wp.z));
}

void MainWindow::onRemoveWaypointClicked() {
    int currentRow = waypointTable_->currentRow();
    if (currentRow >= 0 && currentRow < waypoints_.size()) {
        waypoints_.erase(waypoints_.begin() + currentRow);
        updateWaypointTable();
        logText_->append(QString("[%1] 删除航点: 行 %2").arg(QDateTime::currentDateTime().toString()).arg(currentRow));
    }
}

void MainWindow::onStartMissionClicked() {
    if (waypoints_.empty()) {
        logText_->append(QString("[%1] 无法开始任务：无航点").arg(QDateTime::currentDateTime().toString()));
        return;
    }
    
    missionActive_ = true;
    currentWaypointIndex_ = 0;
    missionTimer_->start();
    logText_->append(QString("[%1] 开始任务，共 %2 个航点").arg(QDateTime::currentDateTime().toString()).arg(waypoints_.size()));
    
    // 更新按钮状态
    startMissionBtn_->setEnabled(false);
    stopMissionBtn_->setEnabled(true);
}

void MainWindow::onStopMissionClicked() {
    missionActive_ = false;
    missionTimer_->stop();
    logText_->append(QString("[%1] 任务已停止").arg(QDateTime::currentDateTime().toString()));
    
    // 更新按钮状态
    startMissionBtn_->setEnabled(connected_ && armed_);
    stopMissionBtn_->setEnabled(false);
}

void MainWindow::onClearWaypointsClicked() {
    waypoints_.clear();
    updateWaypointTable();
    logText_->append(QString("[%1] 清空所有航点").arg(QDateTime::currentDateTime().toString()));
}

void MainWindow::updateMission() {
    if (!missionActive_ || waypoints_.empty()) {
        return;
    }
    
    if (currentWaypointIndex_ >= waypoints_.size()) {
        if (loopMissionCheck_->isChecked()) {
            currentWaypointIndex_ = 0;
        } else {
            onStopMissionClicked();
            return;
        }
    }
    
    WayPoint currentWaypoint = waypoints_[currentWaypointIndex_];
    
    // 计算到当前航点的距离
    double dx = currentX_ - currentWaypoint.x;
    double dy = currentY_ - currentWaypoint.y;
    double dz = currentZ_ - currentWaypoint.z;
    double distance = sqrt(dx * dx + dy * dy + dz * dz);
    
    // 如果接近航点，移动到下一个
    if (distance < waypointTolerance_) {
        currentWaypointIndex_++;
        logText_->append(QString("[%1] 到达航点 %2").arg(QDateTime::currentDateTime().toString()).arg(currentWaypointIndex_));
        return;
    }
    
    // 发送当前航点位置
    if (rosWorker_) {
        QMetaObject::invokeMethod(rosWorker_, "publishSetpoint", Qt::QueuedConnection,
                                  Q_ARG(double, currentWaypoint.x), Q_ARG(double, currentWaypoint.y),
                                  Q_ARG(double, currentWaypoint.z), Q_ARG(double, currentWaypoint.yaw));
    }
}

void MainWindow::onWaypointTableItemChanged(int row, int column) {
    if (row < 0 || row >= waypoints_.size()) {
        return;
    }
    
    QTableWidgetItem* item = waypointTable_->item(row, column);
    if (!item) {
        return;
    }
    
    bool ok;
    double value = item->text().toDouble(&ok);
    if (!ok) {
        return;
    }
    
    switch (column) {
        case 0: waypoints_[row].x = value; break;
        case 1: waypoints_[row].y = value; break;
        case 2: waypoints_[row].z = value; break;
        case 3: waypoints_[row].yaw = value; break;
        case 4: waypoints_[row].speed = value; break;
    }
    
    logText_->append(QString("[%1] 修改航点 %2").arg(QDateTime::currentDateTime().toString()).arg(row));
}

void MainWindow::updateStatusDisplay() {
    // 这个函数可以用来更新显示状态
}

void MainWindow::addWaypoint(const WayPoint& wp) {
    waypoints_.push_back(wp);
    updateWaypointTable();
}

void MainWindow::updateWaypointTable() {
    waypointTable_->setRowCount(waypoints_.size());
    
    for (int i = 0; i < waypoints_.size(); ++i) {
        waypointTable_->setItem(i, 0, new QTableWidgetItem(QString::number(waypoints_[i].x, 'f', 2)));
        waypointTable_->setItem(i, 1, new QTableWidgetItem(QString::number(waypoints_[i].y, 'f', 2)));
        waypointTable_->setItem(i, 2, new QTableWidgetItem(QString::number(waypoints_[i].z, 'f', 2)));
        waypointTable_->setItem(i, 3, new QTableWidgetItem(QString::number(waypoints_[i].yaw, 'f', 2)));
        waypointTable_->setItem(i, 4, new QTableWidgetItem(QString::number(waypoints_[i].speed, 'f', 2)));
    }
}

#include "moc_mainwindow.cpp"