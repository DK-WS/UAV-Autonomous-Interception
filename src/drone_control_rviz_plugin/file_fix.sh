#!/bin/bash

# 一键测试启动脚本
# 无需真实无人机或复杂仿真，直接测试插件功能

set -e

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m'

print_info() {
    echo -e "${BLUE}[INFO]${NC} $1"
}

print_success() {
    echo -e "${GREEN}[SUCCESS]${NC} $1"
}

print_warning() {
    echo -e "${YELLOW}[WARNING]${NC} $1"
}

print_error() {
    echo -e "${RED}[ERROR]${NC} $1"
}

print_info "=== 无人机控制插件一键测试 ==="
echo ""

# 检查ROS环境
if [ -z "$ROS_DISTRO" ]; then
    print_error "ROS环境未设置"
    echo "请运行: source /opt/ros/noetic/setup.bash"
    exit 1
fi

# 检查roscore
print_info "检查roscore状态..."
if ! pgrep -f roscore > /dev/null; then
    print_warning "roscore未运行，正在启动..."
    roscore &
    sleep 3
    print_success "roscore已启动"
else
    print_success "roscore正在运行"
fi

# 创建模拟器脚本
print_info "创建MAVROS模拟器..."
cat > mavros_simulator.py << 'EOF'
#!/usr/bin/env python3

import rospy
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point, Quaternion, Vector3
from std_msgs.msg import Bool

class MAVROSSimulator:
    def __init__(self):
        rospy.init_node('mavros_simulator', anonymous=True)
        
        # 发布者
        self.state_pub = rospy.Publisher('/mavros/state', State, queue_size=10)
        self.odom_pub = rospy.Publisher('/mavros/local_position/odom', Odometry, queue_size=10)
        
        # 状态变量
        self.connected = True
        self.armed = False
        self.mode = "MANUAL"
        self.altitude = 0.0
        self.target_altitude = 0.0
        self.is_taking_off = False
        self.is_landing = False
        
        # 订阅控制命令 - 使用通用Bool类型来避免消息依赖问题
        rospy.Subscriber('/px4ctrl/takeoff_trigger', Bool, self.takeoff_callback)
        rospy.Subscriber('/px4ctrl/land_trigger', Bool, self.land_callback)
        rospy.Subscriber('/px4ctrl/fly_trigger', Bool, self.fly_trigger_callback)
        
        rospy.loginfo("MAVROS模拟器启动完成 - 连接状态: 已连接")
        rospy.loginfo("现在可以测试无人机控制插件了!")
    
    def takeoff_callback(self, msg):
        if msg.data:
            rospy.loginfo("模拟起飞...")
            self.armed = True
            self.mode = "OFFBOARD"
            self.target_altitude = 2.0
            self.is_taking_off = True
            self.is_landing = False
    
    def land_callback(self, msg):
        if msg.data:
            rospy.loginfo("模拟着陆...")
            self.target_altitude = 0.0
            self.is_landing = True
            self.is_taking_off = False
    
    def fly_trigger_callback(self, msg):
        if msg.data:
            rospy.loginfo("开始拦截模式")
            if self.altitude > 0.5:
                self.mode = "OFFBOARD"
        else:
            rospy.loginfo("停止拦截模式")
            self.mode = "AUTO.HOVER"
    
    def update_altitude(self):
        if self.is_taking_off and self.altitude < self.target_altitude:
            self.altitude += 0.05
            if self.altitude >= self.target_altitude:
                self.is_taking_off = False
                self.mode = "AUTO.HOVER"
                rospy.loginfo(f"起飞完成，高度: {self.altitude:.2f}m")
                
        elif self.is_landing and self.altitude > 0:
            self.altitude -= 0.03
            if self.altitude <= 0:
                self.altitude = 0.0
                self.is_landing = False
                self.armed = False
                self.mode = "MANUAL"
                rospy.loginfo("着陆完成")
    
    def publish_state(self):
        state_msg = State()
        state_msg.header.stamp = rospy.Time.now()
        state_msg.connected = self.connected
        state_msg.armed = self.armed
        state_msg.guided = True
        state_msg.manual_input = False
        state_msg.mode = self.mode
        state_msg.system_status = 3
        
        self.state_pub.publish(state_msg)
    
    def publish_odometry(self):
        odom_msg = Odometry()
        odom_msg.header.stamp = rospy.Time.now()
        odom_msg.header.frame_id = "map"
        odom_msg.child_frame_id = "base_link"
        
        odom_msg.pose.pose.position = Point(0.0, 0.0, self.altitude)
        odom_msg.pose.pose.orientation = Quaternion(0.0, 0.0, 0.0, 1.0)
        odom_msg.twist.twist.linear = Vector3(0.0, 0.0, 0.0)
        odom_msg.twist.twist.angular = Vector3(0.0, 0.0, 0.0)
        
        self.odom_pub.publish(odom_msg)
    
    def run(self):
        rate = rospy.Rate(10)
        
        while not rospy.is_shutdown():
            self.update_altitude()
            self.publish_state()
            self.publish_odometry()
            rate.sleep()

if __name__ == '__main__':
    try:
        simulator = MAVROSSimulator()
        simulator.run()
    except rospy.ROSInterruptException:
        pass
EOF

chmod +x mavros_simulator.py

# 创建修改后的插件以使用简化的控制消息
print_info "创建测试专用的插件版本..."
mkdir -p scripts

cat > scripts/test_drone_control.py << 'EOF'
#!/usr/bin/env python3

import rospy
from std_msgs.msg import Bool
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry

class TestDroneController:
    def __init__(self):
        rospy.init_node('test_drone_controller', anonymous=True)
        
        # 发布者 - 使用简化的Bool消息
        self.takeoff_pub = rospy.Publisher('/px4ctrl/takeoff_trigger', Bool, queue_size=10)
        self.land_pub = rospy.Publisher('/px4ctrl/land_trigger', Bool, queue_size=10)
        self.fly_trigger_pub = rospy.Publisher('/px4ctrl/fly_trigger', Bool, queue_size=10)
        
        # 订阅者
        rospy.Subscriber('/mavros/state', State, self.state_callback)
        rospy.Subscriber('/mavros/local_position/odom', Odometry, self.odom_callback)
        
        self.connected = False
        self.armed = False
        self.altitude = 0.0
        
        rospy.loginfo("测试控制器启动完成")
        
        # 创建一个简单的命令行界面
        self.run_interface()
    
    def state_callback(self, msg):
        self.connected = msg.connected
        self.armed = msg.armed
    
    def odom_callback(self, msg):
        self.altitude = msg.pose.pose.position.z
    
    def takeoff(self):
        if self.connected:
            rospy.loginfo("发送起飞命令...")
            self.takeoff_pub.publish(Bool(True))
        else:
            rospy.logwarn("无人机未连接!")
    
    def land(self):
        rospy.loginfo("发送着陆命令...")
        self.land_pub.publish(Bool(True))
    
    def start_intercept(self):
        rospy.loginfo("开始拦截模式...")
        self.fly_trigger_pub.publish(Bool(True))
    
    def stop_intercept(self):
        rospy.loginfo("停止拦截模式...")
        self.fly_trigger_pub.publish(Bool(False))
    
    def show_status(self):
        print(f"\n=== 状态信息 ===")
        print(f"连接状态: {'已连接' if self.connected else '未连接'}")
        print(f"解锁状态: {'已解锁' if self.armed else '已上锁'}")
        print(f"当前高度: {self.altitude:.2f}m")
        print("================\n")
    
    def run_interface(self):
        print("\n=== 无人机控制测试界面 ===")
        print("1: 起飞")
        print("2: 着陆") 
        print("3: 开始拦截")
        print("4: 停止拦截")
        print("5: 显示状态")
        print("q: 退出")
        print("========================\n")
        
        while not rospy.is_shutdown():
            try:
                cmd = input("请输入命令: ").strip()
                
                if cmd == '1':
                    self.takeoff()
                elif cmd == '2':
                    self.land()
                elif cmd == '3':
                    self.start_intercept()
                elif cmd == '4':
                    self.stop_intercept()
                elif cmd == '5':
                    self.show_status()
                elif cmd.lower() == 'q':
                    break
                else:
                    print("无效命令")
                    
            except (EOFError, KeyboardInterrupt):
                break
        
        rospy.loginfo("测试控制器退出")

if __name__ == '__main__':
    controller = TestDroneController()
EOF

chmod +x scripts/test_drone_control.py

# 启动模拟器
print_info "启动MAVROS模拟器..."
python3 mavros_simulator.py &
SIMULATOR_PID=$!

# 等待模拟器启动
sleep 2

# 检查模拟器是否成功启动
if kill -0 $SIMULATOR_PID 2>/dev/null; then
    print_success "MAVROS模拟器启动成功"
else
    print_error "MAVROS模拟器启动失败"
    exit 1
fi

# 验证话题是否存在
print_info "验证MAVROS话题..."
sleep 1

if rostopic list | grep -q "/mavros/state"; then
    print_success "✓ /mavros/state 话题已创建"
else
    print_warning "✗ /mavros/state 话题未找到"
fi

if rostopic list | grep -q "/mavros/local_position/odom"; then
    print_success "✓ /mavros/local_position/odom 话题已创建"
else
    print_warning "✗ /mavros/local_position/odom 话题未找到"
fi

# 检查连接状态
print_info "检查连接状态..."
STATE_OUTPUT=$(timeout 3s rostopic echo /mavros/state -n 1 2>/dev/null || echo "timeout")

if echo "$STATE_OUTPUT" | grep -q "connected: True"; then
    print_success "✓ 模拟连接状态: 已连接"
else
    print_warning "✗ 连接状态检查超时或失败"
fi

echo ""
print_success "=== 测试环境准备完成! ==="
echo ""

print_info "现在您可以:"
echo "1. 启动RViz插件测试:"
echo "   roslaunch drone_control_rviz_plugin drone_control.launch"
echo ""
echo "2. 或使用命令行控制器测试:"
echo "   python3 scripts/test_drone_control.py"
echo ""
echo "3. 手动检查状态:"
echo "   rostopic echo /mavros/state"
echo ""

print_warning "注意: 这是模拟环境，用于测试插件功能"
print_info "按 Ctrl+C 停止模拟器"

# 等待用户中断
trap "echo ''; print_info '正在停止模拟器...'; kill $SIMULATOR_PID 2>/dev/null; print_success '模拟器已停止'; exit 0" INT

# 保持脚本运行
while kill -0 $SIMULATOR_PID 2>/dev/null; do
    sleep 1
done

print_warning "模拟器意外停止"