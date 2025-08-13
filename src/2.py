import numpy as np

def drag_force_3d(rho, Cd, A, v):
    """
    参数:
        rho: 空气密度 (kg/m³)
        Cd: 三轴阻力系数 [Cx, Cy, Cz]
        A: 三轴投影面积 [Ax, Ay, Az] (m²)
        v: 风速向量 [vx, vy, vz] (m/s)
    """
    v_norm = np.linalg.norm(v)
    return -0.5 * rho * np.array(Cd) * np.array(A) * v_norm * v

# 示例计算
rho = 1.225
Cd = [0.8, 0.5, 0.3]  # 三轴阻力系数
A = [1.2, 0.8, 0.5]   # 三轴投影面积 (m²)
v = [5, 3, 0]         # 风速向量 (m/s)

F_d = drag_force_3d(rho, Cd, A, v)  # 输出: [Fx, Fy, Fz]
print(F_d)

