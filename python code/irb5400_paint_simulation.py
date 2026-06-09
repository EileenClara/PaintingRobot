
import sys
import io
import time
import math
import numpy as np

# 修复 Windows GBK
if sys.platform == 'win32':
    sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8', errors='replace')
    sys.stderr = io.TextIOWrapper(sys.stderr.buffer, encoding='utf-8', errors='replace')

import roboticstoolbox as rtb
from spatialmath import SE3
import matplotlib
# 用 Agg 后端, 不弹窗, 适合无头/远程环境
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D


# ============================================
# 喷涂路径生成 (简化版, 来自 paint_pipe_generator.py)
# ============================================

def generate_paint_path_simplified():
    """
    生成简化的喷涂路径, 配合 IRB5400 仿真
    管道: 1500mm 长, 200mm 直径
    位置: 离机器人基座 800mm
    """
    # 管道参数
    PIPE_LENGTH = 1500.0
    PIPE_RADIUS = 100.0
    PIPE_CX, PIPE_CY, PIPE_CZ = 0, 1200, 800  # 管道中心位置 (放在 IRB5400 工作范围内)
    GUN_OFFSET = 100.0  # 喷枪距管面
    HELIX_PITCH = 60.0  # 螺旋间距 (仿真用更大, 加快速度)
    R_gun = PIPE_RADIUS + GUN_OFFSET

    path = []  # [(x, y, z, color), ...]

    z_start = PIPE_CZ - PIPE_LENGTH / 2
    z_end = PIPE_CZ + PIPE_LENGTH / 2

    # 三个颜色段
    colors = ['red', 'blue', 'yellow']
    for ci, color in enumerate(colors):
        z_seg_start = z_start + ci * 500
        z_seg_end = z_seg_start + 500
        seg_len = z_seg_end - z_seg_start
        n_revs = seg_len / HELIX_PITCH
        n_pts = max(2, int(n_revs * 18))  # 仿真用 18 点/转 (生成时用 36)

        for i in range(n_pts + 1):
            t = i / n_pts
            angle = 2 * math.pi * n_revs * t + ci * math.pi / 3  # 错开
            z = z_seg_start + (z_seg_end - z_seg_start) * t
            x = PIPE_CX + R_gun * math.cos(angle)
            y = PIPE_CY + R_gun * math.sin(angle)
            path.append((x, y, z, color))

    return path, PIPE_CX, PIPE_CY, PIPE_CZ, PIPE_RADIUS, PIPE_LENGTH


# ============================================
# IRB5400 模型
# ============================================

def create_irb5400():
    """创建 IRB5400"""
    L = [
        rtb.RevoluteDH(d=0.500, a=0.200, alpha=-np.pi/2, qlim=[-np.pi, np.pi]),
        rtb.RevoluteDH(d=0.000, a=0.800, alpha=0,        qlim=[-np.pi/2, np.pi/2]),
        rtb.RevoluteDH(d=0.000, a=1.000, alpha=0,        qlim=[-np.pi, np.pi]),
        rtb.RevoluteDH(d=1.200, a=0.150, alpha=-np.pi/2, qlim=[-np.pi, np.pi]),
        rtb.RevoluteDH(d=0.000, a=0.000, alpha=np.pi/2,  qlim=[-np.pi, np.pi]),
        rtb.RevoluteDH(d=0.150, a=0.000, alpha=0,        qlim=[-2*np.pi, 2*np.pi]),
    ]
    return rtb.DHRobot(L, name='IRB5400', manufacturer='ABB')


def pose_to_se3(x, y, z, cx, cy, cz):
    """
    构造一个 SE3 变换: 位置 (x,y,z), Z 轴指向 (cx,cy,cz)
    """
    # 默认工具 Z 向上 (0, 0, 1)
    # 目标: 让 Z 指向 (cx,cy,cz)
    dx, dy, dz = cx - x, cy - y, cz - z
    length = math.sqrt(dx**2 + dy**2 + dz**2)
    if length < 1e-6:
        return SE3(x, y, z)
    dx, dy, dz = dx/length, dy/length, dz/length

    # 旋转轴 = cross((0,0,1), (dx,dy,dz)) = (dy, -dx, 0)
    axis_x, axis_y, axis_z = dy, -dx, 0
    axis_len = math.sqrt(axis_x**2 + axis_y**2 + axis_z**2)
    if axis_len < 1e-6:
        if dz > 0:
            return SE3(x, y, z) * SE3.Ry(0)
        else:
            return SE3(x, y, z) * SE3.Ry(math.pi)

    axis_x, axis_y, axis_z = axis_x/axis_len, axis_y/axis_len, axis_z/axis_len
    angle = math.acos(max(-1, min(1, dz)))
    return SE3(x, y, z) * SE3.AngVec(angle, [axis_x, axis_y, axis_z])


# ============================================
# 仿真主程序
# ============================================

def simulate_painting():
    print("=" * 70)
    print("  IRB5400 喷涂机器人仿真")
    print("=" * 70)

    # 1. 创建机器人
    print("\n[1/4] 创建 IRB5400 模型...")
    robot = create_irb5400()
    print("    ✓ 模型就绪")

    # 2. 生成喷涂路径
    print("\n[2/4] 生成喷涂路径...")
    path, pipe_cx, pipe_cy, pipe_cz, pipe_r, pipe_l = generate_paint_path_simplified()
    print(f"    ✓ 共 {len(path)} 个路径点")
    for color in ['red', 'blue', 'yellow']:
        cnt = sum(1 for _, _, _, c in path if c == color)
        print(f"      • {color:8s}: {cnt} 个点")

    # 3. 逆运动学, 求每个路径点的关节角
    print("\n[3/4] 逆运动学求解 (这一步可能需要几秒)...")
    q_traj = []  # 关节角序列
    failed = 0
    # 用一个简单姿态作为种子
    q_seed = np.array([0, -0.3, 0.3, 0, 0.5, 0])

    for i, (x, y, z, color) in enumerate(path):
        # 简化: 只用位置, 姿态用"接近对齐" (不要求精确指向)
        # 这样 IK 更容易收敛
        T_target = SE3(x/1000, y/1000, z/1000)  # mm -> m
        # 让 Z 轴大致朝下 (-Z 方向)
        T_target = T_target * SE3.Rx(np.pi)  # 翻转, 让末端朝下

        try:
            # 用 LM 算法, 不强制 joint limits, 加快收敛
            sol = robot.ikine_LM(T_target, q0=q_seed)
            if sol.success:
                q_traj.append(sol.q)
                q_seed = sol.q
            else:
                q_traj.append(q_seed)
                failed += 1
        except Exception as e:
            q_traj.append(q_seed)
            failed += 1

    print(f"    ✓ 求解完成 (成功 {len(q_traj)-failed}/{len(q_traj)}, 失败 {failed} 个用上次解)")

    if failed > len(q_traj) * 0.5:
        print("    ⚠ 警告: 大量 IK 失败, 路径可能不在工作空间内")
        print("    建议: 把管道位置改近一些 (减小 PIPE_CY)")

    # 4. 仿真 + 可视化
    print("\n[4/4] 启动仿真...")
    print("    3D 窗口会显示机器人走喷涂路径的过程")
    print("    关闭窗口或按 Ctrl+C 退出\n")

    # 用后端 backend
    fig = plt.figure(figsize=(16, 8))

    # 子图 1: 3D 机器人 + 路径
    ax_3d = fig.add_subplot(121, projection='3d')

    # 画管道
    theta = np.linspace(0, 2*np.pi, 30)
    z_pipe = np.linspace(pipe_cz - pipe_l/2, pipe_cz + pipe_l/2, 30)
    T_grid, Z_grid = np.meshgrid(theta, z_pipe)
    Xp = pipe_cx + pipe_r * np.cos(T_grid)
    Yp = pipe_cy + pipe_r * np.sin(T_grid)
    ax_3d.plot_surface(Xp, Yp, Z_grid, alpha=0.15, color='lightgray', edgecolor='gray', linewidth=0.2)

    # 画路径
    color_map = {'red': '#e74c3c', 'blue': '#3498db', 'yellow': '#f1c40f'}
    for color in ['red', 'blue', 'yellow']:
        cps = [(x, y, z) for x, y, z, c in path if c == color]
        if cps:
            xs = [p[0] for p in cps]
            ys = [p[1] for p in cps]
            zs = [p[2] for p in cps]
            ax_3d.plot(xs, ys, zs, 'o', color=color_map[color], markersize=1.5, alpha=0.5)

    ax_3d.set_xlabel('X (mm)')
    ax_3d.set_ylabel('Y (mm)')
    ax_3d.set_zlabel('Z (mm)')
    ax_3d.set_title('IRB5400 + Paint Path')

    # 子图 2: 关节角变化
    ax_joint = fig.add_subplot(322)
    q_arr = np.array(q_traj)
    for j in range(6):
        ax_joint.plot(np.degrees(q_arr[:, j]), label=f'J{j+1}', linewidth=1)
    ax_joint.set_xlabel('Path point')
    ax_joint.set_ylabel('Joint angle (deg)')
    ax_joint.set_title('Joint Trajectories')
    ax_joint.legend(fontsize=7, ncol=3)
    ax_joint.grid(True, alpha=0.3)

    # 子图 3: 末端位置 vs 目标
    ax_pos = fig.add_subplot(324)
    actual_pos = []
    for q in q_traj:
        T = robot.fkine(q)
        actual_pos.append(T.t * 1000)
    actual_pos = np.array(actual_pos)
    target_pos = np.array([(x, y, z) for x, y, z, c in path])

    for dim, label, color in zip(range(3), ['X', 'Y', 'Z'], ['red', 'green', 'blue']):
        ax_pos.plot(target_pos[:, dim], label=f'{label} target', color=color, linestyle='--', alpha=0.5)
        ax_pos.plot(actual_pos[:, dim], label=f'{label} actual', color=color, linewidth=1.5)
    ax_pos.set_xlabel('Path point')
    ax_pos.set_ylabel('Position (mm)')
    ax_pos.set_title('End-Effector: Target vs Actual')
    ax_pos.legend(fontsize=7, ncol=3)
    ax_pos.grid(True, alpha=0.3)

    # 子图 4: 跟踪误差
    ax_err = fig.add_subplot(326)
    err = np.linalg.norm(actual_pos - target_pos, axis=1)
    ax_err.plot(err, color='red', linewidth=1.5)
    ax_err.axhline(y=err.mean(), color='blue', linestyle='--', label=f'Mean={err.mean():.2f}mm')
    ax_err.set_xlabel('Path point')
    ax_err.set_ylabel('Tracking error (mm)')
    ax_err.set_title(f'Position Error (max={err.max():.2f}mm)')
    ax_err.legend()
    ax_err.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig('irb5400_simulation.png', dpi=100, bbox_inches='tight')
    plt.close(fig)  # 不弹窗
    print("    ✓ 仿真图已保存: irb5400_simulation.png")

    # 用 matplotlib 动画代替 Swift (避免阻塞)
    print("\n生成 matplotlib 3D 动画...")
    # 注意: Agg 后端不支持动画, 这里只生成多姿态叠加图
    from mpl_toolkits.mplot3d.art3d import Line3DCollection

    # 在 ax_3d 上画机器人 (用每帧的关节位置)
    def update_frame(i):
        idx = i * max(1, len(q_traj) // 60)  # 60 帧
        if idx >= len(q_traj):
            idx = len(q_traj) - 1
        q = q_traj[idx]

        # 画机器人的连杆
        try:
            # 用 rtb 的 plot 画当前姿态
            robot.plot(q, block=False, fig=fig, ax=ax_3d, movie=False)
        except Exception as e:
            pass
        return []

    # 简化: 直接用一张子图, 标出当前位置
    print("    使用 matplotlib 3D 静态图 (不依赖 Swift 后端)")

    # 在 3D 图上画机器人在几个关键姿态
    sample_indices = [0, len(q_traj)//4, len(q_traj)//2, 3*len(q_traj)//4, len(q_traj)-1]
    colors_idx = ['red', 'blue', 'green', 'orange', 'purple']
    for idx, col in zip(sample_indices, colors_idx):
        q = q_traj[idx]
        # 用 fkine_all 算每个关节位置, 转成 numpy 数组
        try:
            T_all = robot.fkine_all(q)  # spatialmath.SE3 list
            # 转 numpy
            if hasattr(T_all, 'data'):
                T_list = [np.eye(4)] + [np.array(T) for T in T_all]
            else:
                T_list = [np.eye(4)] + [np.array(T.A) if hasattr(T, 'A') else np.array(T) for T in T_all]
        except Exception as e:
            print(f"    ⚠ fkine_all 失败: {e}, 用基础方法")
            T_list = [np.eye(4)]
            T = np.eye(4)
            for j, link in enumerate(robot.links):
                try:
                    d, a, alpha = link.d, link.a, link.alpha
                    theta = q[j] + (link.offset if hasattr(link, 'offset') else 0)
                    ct, st = np.cos(theta), np.sin(theta)
                    ca, sa = np.cos(alpha), np.sin(alpha)
                    A = np.array([
                        [ct, -st*ca,  st*sa, a*ct],
                        [st,  ct*ca, -ct*sa, a*st],
                        [0,   sa,     ca,    d],
                        [0,   0,      0,     1]
                    ])
                    T = T @ A
                except Exception as e2:
                    pass
                T_list.append(T.copy())

        # 提取位置 (mm)
        xs = [float(T[0, 3]) for T in T_list] * 1000
        ys = [float(T[1, 3]) for T in T_list] * 1000
        zs = [float(T[2, 3]) for T in T_list] * 1000
        ax_3d.plot(xs, ys, zs, 'o-', color=col, linewidth=2, markersize=4, alpha=0.7, label=f't={idx/len(q_traj):.0%}')
    ax_3d.legend(fontsize=7)

    # 保存最终图 (不弹窗, 用 Agg 后端)
    plt.savefig('irb5400_simulation_full.png', dpi=100, bbox_inches='tight')
    plt.close(fig)
    print("    ✓ 完整仿真图已保存: irb5400_simulation_full.png")

    plt.show()
    print("\n✓ 全部完成!")


if __name__ == "__main__":
    simulate_painting()
