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
