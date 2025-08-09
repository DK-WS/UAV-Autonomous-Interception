#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QLabel>
#include <QPushButton>
#include <QLineEdit>
#include <QTextEdit>
#include <QGroupBox>
#include <QSlider>
#include <QSpinBox>
#include <QDoubleSpinBox>
#include <QComboBox>
#include <QTimer>
#include <QThread>
#include <QMutex>
#include <QProgressBar>
#include <QTableWidget>
#include <QHeaderView>
#include <QCheckBox>

#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/BatteryState.h>
#include <std_msgs/String.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/CommandTOL.h>

#include <vector>
#include <memory>

QT_BEGIN_NAMESPACE
QT_END_NAMESPACE

struct WayPoint {
    double x, y, z;
    double yaw;
    double speed;
    WayPoint(double x = 0, double y = 0, double z = 0, double yaw = 0, double speed = 1.0) 
        : x(x), y(y), z(z), yaw(yaw), speed(speed) {}
};

class RosWorker : public QObject {
    Q_OBJECT

public:
    RosWorker();
    ~RosWorker();

public slots:
    void doWork();
    void publishSetpoint(double x, double y, double z, double yaw);
    void armDisarm(bool arm);
    void setMode(const QString& mode);
    void takeoff(double altitude);
    void land();

signals:
    void poseReceived(double x, double y, double z, double roll, double pitch, double yaw);
    void velocityReceived(double vx, double vy, double vz);
    void batteryReceived(double voltage, double percentage);
    void stateReceived(bool connected, bool armed, QString mode);

private:
    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
    void velocityCallback(const geometry_msgs::Twist::ConstPtr& msg);
    void batteryCallback(const sensor_msgs::BatteryState::ConstPtr& msg);
    void stateCallback(const mavros_msgs::State::ConstPtr& msg);
    
    double quaternionToYaw(double x, double y, double z, double w);

    ros::NodeHandle nh_;
    ros::Subscriber pose_sub_;
    ros::Subscriber vel_sub_;
    ros::Subscriber battery_sub_;
    ros::Subscriber state_sub_;
    ros::Publisher setpoint_pub_;
    ros::ServiceClient arming_client_;
    ros::ServiceClient set_mode_client_;
    ros::ServiceClient takeoff_client_;
    ros::ServiceClient land_client_;
    
    QMutex mutex_;
};

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    MainWindow(QWidget *parent = nullptr);
    ~MainWindow();

private slots:
    void onPoseReceived(double x, double y, double z, double roll, double pitch, double yaw);
    void onVelocityReceived(double vx, double vy, double vz);
    void onBatteryReceived(double voltage, double percentage);
    void onStateReceived(bool connected, bool armed, QString mode);
    
    void onConnectClicked();
    void onArmClicked();
    void onTakeoffClicked();
    void onLandClicked();
    void onSetModeClicked();
    void onGoToClicked();
    void onAddWaypointClicked();
    void onRemoveWaypointClicked();
    void onStartMissionClicked();
    void onStopMissionClicked();
    void onClearWaypointsClicked();
    
    void updateMission();
    void onWaypointTableItemChanged(int row, int column);

private:
    void setupUI();
    void setupRosWorker();
    void updateStatusDisplay();
    void addWaypoint(const WayPoint& wp);
    void updateWaypointTable();
    
    // UI组件
    QWidget* centralWidget_;
    QVBoxLayout* mainLayout_;
    
    // 状态显示区域
    QGroupBox* statusGroup_;
    QLabel* connectionLabel_;
    QLabel* positionLabel_;
    QLabel* velocityLabel_;
    QLabel* batteryLabel_;
    QLabel* flightModeLabel_;
    QLabel* armedLabel_;
    QProgressBar* batteryBar_;
    
    // 控制区域
    QGroupBox* controlGroup_;
    QPushButton* connectBtn_;
    QPushButton* armBtn_;
    QPushButton* takeoffBtn_;
    QPushButton* landBtn_;
    QComboBox* modeCombo_;
    QPushButton* setModeBtn_;
    QDoubleSpinBox* takeoffAltSpin_;
    
    // 手动控制区域
    QGroupBox* manualGroup_;
    QDoubleSpinBox* targetXSpin_;
    QDoubleSpinBox* targetYSpin_;
    QDoubleSpinBox* targetZSpin_;
    QDoubleSpinBox* targetYawSpin_;
    QPushButton* goToBtn_;
    
    // 任务规划区域
    QGroupBox* missionGroup_;
    QTableWidget* waypointTable_;
    QPushButton* addWaypointBtn_;
    QPushButton* removeWaypointBtn_;
    QPushButton* startMissionBtn_;
    QPushButton* stopMissionBtn_;
    QPushButton* clearWaypointsBtn_;
    QCheckBox* loopMissionCheck_;
    
    // 日志区域
    QGroupBox* logGroup_;
    QTextEdit* logText_;
    
    // ROS相关
    QThread* rosThread_;
    RosWorker* rosWorker_;
    QTimer* missionTimer_;
    
    // 状态变量
    bool connected_;
    bool armed_;
    QString currentMode_;
    double currentX_, currentY_, currentZ_;
    double currentRoll_, currentPitch_, currentYaw_;
    double currentVx_, currentVy_, currentVz_;
    double batteryVoltage_, batteryPercentage_;
    
    // 任务相关
    std::vector<WayPoint> waypoints_;
    int currentWaypointIndex_;
    bool missionActive_;
    double waypointTolerance_;
};

#endif // MAINWINDOW_H