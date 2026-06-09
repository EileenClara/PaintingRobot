import sys
import io
import time
import numpy as np

# 修复 Windows GBK 编码
if sys.platform == 'win32':
    sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8', errors='replace')
    sys.stderr = io.TextIOWrapper(sys.stderr.buffer, encoding='utf-8', errors='replace')

import roboticstoolbox as rtb


def create_irb5400():
    """
    创建 IRB5400 喷涂机器人模型
    标准 DH 参数 (单位: 米)
    """
    # IRB5400 主要参数:
    # - 负载 12kg
    # - 工作半径 1620mm
    # - 中空手腕 (穿喷涂管路)
    # - 6 自由度全旋转关节

    L = [
        rtb.RevoluteDH(d=0.500, a=0.200, alpha=-np.pi/2, qlim=[-np.pi, np.pi]),         # J1: 底座旋转
        rtb.RevoluteDH(d=0.000, a=0.800, alpha=0,        qlim=[-np.pi/2, np.pi/2]),      # J2: 大臂
        rtb.RevoluteDH(d=0.000, a=1.000, alpha=0,        qlim=[-np.pi, np.pi]),         # J3: 小臂 (平行连杆)
        rtb.RevoluteDH(d=1.200, a=0.150, alpha=-np.pi/2, qlim=[-np.pi, np.pi]),         # J4: 手腕旋转
        rtb.RevoluteDH(d=0.000, a=0.000, alpha=np.pi/2,  qlim=[-np.pi, np.pi]),         # J5: 手腕弯曲
        rtb.RevoluteDH(d=0.150, a=0.000, alpha=0,        qlim=[-2*np.pi, 2*np.pi]),     # J6: 末端旋转
    ]

    robot = rtb.DHRobot(
        L,
        name='IRB5400',
        manufacturer='ABB',
        comment='Painting robot, 12kg payload, 1620mm reach'
    )

    return robot


def demo_robot():
    """演示 IRB5400"""
    print("=" * 70)
    print("  ABB IRB5400 喷涂机器人")
    print("=" * 70)

    robot = create_irb5400()
    print(robot)

    # 喷涂常用姿态: 末端朝下
    q_paint = [0, -0.5, 0.5, 0, 0.8, 0]
    print(f"\n喷涂姿态 (q_paint): {[f'{x:.2f}' for x in q_paint]} (rad)")

    # 正运动学
    T = robot.fkine(q_paint)
    pos = T.t
    print(f"末端位置: x={pos[0]*1000:.1f}, y={pos[1]*1000:.1f}, z={pos[2]*1000:.1f} (mm)")

    # 3D 可视化
    print("\n弹出 3D 窗口...")
    env = robot.plot(q_paint, block=False)  # 不阻塞, 后面还要用

    # 等 1 秒让窗口起来
    time.sleep(1.0)

    return robot, env, q_paint


if __name__ == "__main__":
    robot, env, q_paint = demo_robot()

    print("\n按 Ctrl+C 关闭窗口, 或等 5 秒自动继续...")

    # 让窗口多停一会, 你可以拖动视角看
    try:
        time.sleep(5)
    except KeyboardInterrupt:
        pass

    print("\n✓ IRB5400 模型创建成功!")
    print("  接下来可以用它来做喷涂仿真了")
