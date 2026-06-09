import sys
import io

# 修复 Windows 控制台 GBK 编码问题
if sys.platform == 'win32':
    sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8', errors='replace')
    sys.stderr = io.TextIOWrapper(sys.stderr.buffer, encoding='utf-8', errors='replace')

import roboticstoolbox as rtb
import numpy as np
from spatialmath import SE3

# ====== 创建 6 自由度机械臂 (球形腕) ======
# 原 MATLAB: L1 = Link('d', 0.1, 'a', 0, 'alpha', pi/2);
#           L2 = Link('d', 0,   'a', 0.5, 'alpha', 0, 'offset', pi/2);
#           ...
L1 = rtb.RevoluteDH(d=0.1, a=0,   alpha=np.pi/2)
L2 = rtb.RevoluteDH(d=0,   a=0.5, alpha=0,         offset=np.pi/2)
L3 = rtb.RevoluteDH(d=0,   a=0.1, alpha=np.pi/2,   offset=np.pi/4)
L4 = rtb.RevoluteDH(d=0.8, a=0,   alpha=-np.pi/2)
L5 = rtb.RevoluteDH(d=0,   a=0.1, alpha=np.pi/2)
L6 = rtb.RevoluteDH(d=0.1, a=0,   alpha=0)

robot = rtb.DHRobot([L1, L2, L3, L4, L5, L6], name='6DOF Arm')
print(robot)  # 显示机器人参数

# ====== 正运动学 FK ======
theta = [np.pi/4, -np.pi/3, np.pi/6, np.pi/4, -np.pi/3, np.pi/6]
T = robot.fkine(theta)  # 末端位姿 (4x4 变换矩阵)
print("\n正运动学结果 T =")
print(T)

# ====== 逆运动学 IK ======
q_ik = robot.ikine_LM(T)  # 用 Levenberg-Marquardt 法求逆解
print(f"\n逆解 q = {q_ik.q} (单位: rad)")

# ====== 雅可比矩阵 ======
J = robot.jacob0(theta)
print("\n雅可比矩阵 J =")
print(J)

# ====== 3D 可视化 ======
print("\n弹出 3D 机器人窗口...")
robot.plot(theta, block=True)  # block=True 会等窗口关闭再继续
