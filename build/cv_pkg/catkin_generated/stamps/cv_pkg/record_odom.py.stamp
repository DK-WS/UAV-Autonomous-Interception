# 订阅mavros/global_position/global 获取无人机的经纬高

import rospy
import numpy as np
from sensor_msgs.msg import NavSatFix
from mavros_msgs.msg import HomePosition
import math
import scipy.io  # 新增导入
from std_msgs.msg import Bool
from geometry_msgs.msg import PointStamped,Pose  # 新增导入
from nav_msgs.msg import Odometry

class RecordOdom:
    def __init__(self):
        self.uav0_home_position_sub =  rospy.Subscriber('/uav0/mavros/home_position/home', HomePosition, self.uav0_home_position_callback)
        self.uav1_home_position_sub =  rospy.Subscriber('/uav1/mavros/home_position/home', HomePosition, self.uav1_home_position_callback)
        self.uav0_glb_odom_sub = rospy.Subscriber('/uav0/mavros/global_position/global', NavSatFix, self.uav0_glb_callback)
        self.uav1_glb_odom_sub = rospy.Subscriber('/uav1/mavros/global_position/global', NavSatFix, self.uav1_glb_callback)
        
        self.uav0_local_odom_sub = rospy.Subscriber('/uav0/mavros/local_position/odom', Odometry, self.uav0_local_odom_callback)



        self.fly_trigger_sub = rospy.Subscriber('/fly_trigger',Bool,self.fly_trigger_callback) # 触发拦截订阅
        self.pixel_sub = rospy.Subscriber("/cv_hsv/Pixel",Pose,self.pixel_callback)
        self.current_pixels = None
        self.pixels=[] # 用于存储目标像素位置
        self.triggered = False


        self.uav0_home_position = None
        self.uav1_home_position = None

        self.uav0_current_position = None
        self.uav1_current_position = None
        self.uav0_current_velocity = None

        self.enu_positions_uav0 = []  # 用于存储UAV0的ENU位置
        self.enu_positions_uav1 = []  # 用于存储UAV1的ENU位置
        self.uav0_velocity = [] # 用于存储UAV0的速度

        self.uav0_enu_pub = rospy.Publisher('/uav0/enu_position', PointStamped, queue_size=10)  # UAV0 ENU位置发布器
        self.uav1_enu_pub = rospy.Publisher('/uav1/enu_position', PointStamped, queue_size=10)  # UAV1 ENU位置发布器


        self.start_time = rospy.Time.now()  # 记录开始时间
        self.end_time = None  # 记录结束时间

    def fly_trigger_callback(self,msg):
        self.triggered = msg.data

    def pixel_callback(self,msg):
        self.current_pixels = msg


    def uav0_local_odom_callback(self, msg):
        # 获取uav0的姿态
        q_now = np.array([msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w])
        # 获取uav0的速度
        linear_velocity = np.array([msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z])
        # 转换到世界坐标系的速度
        # 计算当前姿态的旋转矩阵
        R = np.array([[1 - 2 * (q_now[1] ** 2 + q_now[2] ** 2), 2 * (q_now[0] * q_now[1] - q_now[3] * q_now[2]), 2 * (q_now[0] * q_now[2] + q_now[3] * q_now[1])],
                      [2 * (q_now[0] * q_now[1] + q_now[3] * q_now[2]), 1 - 2 * (q_now[0] ** 2 + q_now[2] ** 2), 2 * (q_now[1] * q_now[2] - q_now[3] * q_now[0])],
                      [2 * (q_now[0] * q_now[2] - q_now[3] * q_now[1]), 2 * (q_now[1] * q_now[2] + q_now[3] * q_now[0]), 1 - 2 * (q_now[0] ** 2 + q_now[1] ** 2)]])
        # 计算当前速度在世界坐标系下的速度
        world_velocity = np.dot(R, linear_velocity)
        self.uav0_current_velocity = world_velocity  # 更新uav0的速度

    def uav0_home_position_callback(self, msg):
        self.uav0_home_position = (msg.geo.latitude, msg.geo.longitude, msg.geo.altitude)

        
    def uav1_home_position_callback(self, msg):
        self.uav1_home_position = (msg.geo.latitude, msg.geo.longitude, msg.geo.altitude)
        
    def uav0_glb_callback(self, msg):
        self.uav0_current_position = (msg.latitude, msg.longitude, msg.altitude)
        
    def uav1_glb_callback(self, msg):
        self.uav1_current_position = (msg.latitude, msg.longitude, msg.altitude)  

    def global_to_enu(self, global_position, home_position):
        """
        将全局坐标转换到ENU坐标系
        :param global_position: (latitude, longitude, altitude)
        :param home_position: (latitude, longitude, altitude)
        :return: (x, y, z) in ENU
        """
        earth_radius = 6378137.0  # 地球半径（单位：米）
        d_lat = math.radians(global_position[0] - home_position[0])
        d_lon = math.radians(global_position[1] - home_position[1])
        d_alt = global_position[2] - home_position[2]

        x = earth_radius * d_lon * math.cos(math.radians(home_position[0]))
        y = earth_radius * d_lat
        z = d_alt

        return x, y, z

    def publish_enu_position(self, enu_position, publisher, frame_id="map"):
        """
        发布ENU位置到RViz
        :param enu_position: (x, y, z) in ENU
        :param publisher: ROS Publisher
        :param frame_id: 坐标系ID
        """
        point_msg = PointStamped()
        point_msg.header.stamp = rospy.Time.now()
        point_msg.header.frame_id = frame_id
        point_msg.point.x = enu_position[0]
        point_msg.point.y = enu_position[1]
        point_msg.point.z = enu_position[2]
        publisher.publish(point_msg)
        
    def run(self):
        # 将全局坐标转换到以uav0home_position为原点，uav0home_position机头朝向建立的ENU坐标系下
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            if self.uav0_home_position:
                # 从triggered = True开始记录
                if self.triggered:
                    if self.uav0_current_position:
                        now_time = rospy.Time.now().to_nsec()
                        enu_position_uav0 = self.global_to_enu(self.uav0_current_position, self.uav0_home_position)
                        # 当前位置添加时间辍
                        enu_position_uav0 = (enu_position_uav0[0], enu_position_uav0[1], enu_position_uav0[2], now_time)
                        self.enu_positions_uav0.append(enu_position_uav0)  # 保存到列表
                        self.uav0_velocity.append(self.uav0_current_velocity) # 保存速度
                        rospy.loginfo(f"ENU Position of UAV0: {enu_position_uav0}")
                        self.publish_enu_position(enu_position_uav0, self.uav0_enu_pub)  # 发布到RViz
                    if self.uav1_current_position:
                        now_time = rospy.Time.now().to_nsec()
                        enu_position_uav1 = self.global_to_enu(self.uav1_current_position, self.uav0_home_position)
                        # 当前位置添加时间辍
                        enu_position_uav1 = (enu_position_uav1[0], enu_position_uav1[1], enu_position_uav1[2], now_time)
                        self.enu_positions_uav1.append(enu_position_uav1)  # 保存到列表
                        rospy.logwarn(f"ENU Position of UAV1: {enu_position_uav1}")
                        self.publish_enu_position(enu_position_uav1, self.uav1_enu_pub)  # 发布到RViz
                    if self.current_pixels:
                        now_time = rospy.Time.now().to_nsec()
                        err_u = self.current_pixels.position.x
                        err_n = self.current_pixels.position.y
                        self.pixels.append((err_u,err_n))
                    # 当uav0和uav1的x轴误差<0.01时，停止记录
                    if abs(self.enu_positions_uav0[-1][0] - self.enu_positions_uav1[-1][0]) < 0.01 and abs(self.enu_positions_uav0[-1][1] - self.enu_positions_uav1[-1][1]) < 0.01:
                        rospy.loginfo("UAV0 and UAV1 are close enough, stopping recording.")
                        break
                else:
                    rospy.loginfo("Waiting for trigger...")
            rate.sleep()
        rospy.spin()

    def save_to_mat(self):
        """
        将ENU位置保存到.mat文件
        """
        # 结束时间
        self.end_time = rospy.Time.now()
        # 计算持续时间
        duration = (self.end_time - self.start_time).to_sec()
        print(duration)
        data = {
            'enu_positions_uav0': self.enu_positions_uav0,
            'enu_velocity_uav0': self.uav0_velocity,
            'enu_positions_uav1': self.enu_positions_uav1,
            'pixels': self.pixels,
            'duration': duration
        }
        scipy.io.savemat('enu_positions.mat', data)
        rospy.loginfo("ENU positions saved to enu_positions.mat")

if __name__ == '__main__': 
    rospy.init_node('record_odom_node', anonymous=True)
    record_odom = RecordOdom()
    try:
        record_odom.run()
    except rospy.ROSInterruptException:
        pass
    finally:
        pass
        record_odom.save_to_mat()  # 在节点退出时保存数据


