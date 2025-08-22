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
