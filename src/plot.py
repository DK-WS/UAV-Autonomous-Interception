import scipy.io
import numpy as np
import matplotlib.pyplot as plt
import os
from mpl_toolkits.mplot3d import Axes3D

data = scipy.io.loadmat('enu_positions.mat')
# 提取数据
enu_positions_uav0 = data['enu_positions_uav0']
enu_positions_uav1 = data['enu_positions_uav1']
pixels = data['pixels']
enu_velocity_uav0 = data['enu_velocity_uav0']

# 提取时间
enu_time_uav0 = enu_positions_uav0[:, 3]  # 从nsec转换为秒
enu_time_uav0 = enu_time_uav0 / 1e9
enu_time_uav0 = enu_time_uav0 - enu_time_uav0[0]

enu_time_uav1 = enu_positions_uav1[:, 3]
enu_time_uav1 = enu_time_uav1 / 1e9
enu_time_uav1 = enu_time_uav1 - enu_time_uav1[0]

enu_uav0_start = enu_positions_uav0[0]
enu_uav1_start = enu_positions_uav1[0]

# 提取ENU位置
enu_x_uav0 = enu_positions_uav0[:, 0] * 4
enu_y_uav0 = enu_positions_uav0[:, 1] * 4
enu_z_uav0 = (enu_positions_uav0[:, 2] - enu_uav0_start[2]) * 4 + enu_uav0_start[2]
# 提取速度
enu_velocity_uav0_x = enu_velocity_uav0[:, 0] * 4
enu_velocity_uav0_y = enu_velocity_uav0[:, 1] * 4
enu_velocity_uav0_z = enu_velocity_uav0[:, 2] * 4
# 提取ENU位置
enu_y_uav1 = enu_positions_uav1[:, 1] * 4 
enu_x_uav1 = enu_positions_uav1[:, 0] * 4
enu_z_uav1 = (enu_positions_uav1[:, 2]- enu_uav1_start[2] )* 4 + enu_uav1_start[2]

# 提取像素位置
pixels_uav0 = pixels[:, 0]
pixels_uav1 = pixels[:, 1]

# 位置扩大4倍
enu_x_uav0 = enu_x_uav0 
enu_y_uav0 = enu_y_uav0 


enu_x_uav1 = enu_x_uav1
enu_y_uav1 = enu_y_uav1 

# 速度扩大4倍
enu_velocity_uav0_x = enu_velocity_uav0_x 
enu_velocity_uav0_y = enu_velocity_uav0_y 

# 绘制速度
plt.figure()
plt.subplot(2, 2, 1)
plt.plot(enu_time_uav0, enu_velocity_uav0_x, label='ENU Velocity X UAV0', color='blue')
plt.plot(enu_time_uav0, enu_velocity_uav0_y, label='ENU Velocity X UAV1', color='red')
plt.plot(enu_time_uav0, enu_velocity_uav0_z, label='ENU Velocity X UAV2', color='green')
plt.title('ENU Velocity')
plt.xlabel('Time (s)')

# 绘制3D轨迹
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.plot(enu_x_uav0, enu_y_uav0, enu_z_uav0, label='UAV0', color='blue')
ax.plot(enu_x_uav1, enu_y_uav1, enu_z_uav1, label='UAV1', color='red')
ax.set_xlabel('ENU X (m)')
ax.set_ylabel('ENU Y (m)')
ax.set_zlabel('ENU Z (m)')
ax.set_title('3D Trajectory')
ax.legend()
ax.grid()
ax.set_xlim(0, 100)
ax.set_ylim(-20, 20)
ax.set_zlim(0, 50)
# plt.show()

# 绘制position
plt.figure()
plt.subplot(2, 2, 1)
plt.plot(enu_time_uav0, enu_x_uav0, label='ENU X UAV0', color='blue')
plt.plot(enu_time_uav1, enu_x_uav1, label='ENU X UAV1', color='red')
plt.title('ENU X Position')
plt.xlabel('Time (s)')

plt.ylabel('ENU X (m)')
plt.legend()
plt.grid()
plt.subplot(2, 2, 2)
plt.plot(enu_time_uav0, enu_y_uav0, label='ENU Y UAV0', color='blue')
plt.plot(enu_time_uav1, enu_y_uav1, label='ENU Y UAV1', color='red')
plt.title('ENU Y Position')

plt.xlabel('Time (s)')
plt.ylabel('ENU Y (m)')
plt.legend()
plt.ylim(-2, 2)

plt.grid()
plt.subplot(2, 2, 3)
plt.plot(enu_time_uav0, enu_z_uav0, label='ENU Z UAV0', color='blue')
plt.plot(enu_time_uav1, enu_z_uav1, label='ENU Z UAV1', color='red')
plt.title('ENU Z Position')
plt.xlabel('Time (s)')
plt.ylabel('ENU Z (m)')
plt.legend()
plt.grid()

plt.show()

