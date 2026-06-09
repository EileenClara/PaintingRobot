import sys
import io
import math
import numpy as np

# 修复 Windows GBK
if sys.platform == 'win32':
    sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8', errors='replace')
    sys.stderr = io.TextIOWrapper(sys.stderr.buffer, encoding='utf-8', errors='replace')

# 用 TkAgg 后端支持动画
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from mpl_toolkits.mplot3d import Axes3D
import roboticstoolbox as rtb
from spatialmath import SE3


# ============================================
# 喷涂路径生成
# ============================================

def generate_paint_path():
    PIPE_LENGTH = 1500.0
    PIPE_RADIUS = 100.0
    PIPE_CX, PIPE_CY, PIPE_CZ = 0, 1200, 800
    GUN_OFFSET = 100.0
    HELIX_PITCH = 60.0
    R_gun = PIPE_RADIUS + GUN_OFFSET
    z_start = PIPE_CZ - PIPE_LENGTH / 2
    z_end = PIPE_CZ + PIPE_LENGTH / 2

    path = []
    for ci, color in enumerate(['red', 'blue', 'yellow']):
        z0 = z_start + ci * 500
        z1 = z0 + 500
        seg_len = z1 - z0
        n_revs = seg_len / HELIX_PITCH
        n_pts = max(2, int(n_revs * 18))
        for i in range(n_pts + 1):
            t = i / n_pts
            angle = 2 * math.pi * n_revs * t + ci * math.pi / 3
            z = z0 + (z1 - z0) * t
            x = PIPE_CX + R_gun * math.cos(angle)
            y = PIPE_CY + R_gun * math.sin(angle)
            path.append((x, y, z, color))
    return path, (PIPE_CX, PIPE_CY, PIPE_CZ, PIPE_RADIUS, PIPE_LENGTH)


# ============================================
# IRB5400 模型
# ============================================

def create_irb5400():
    L = [
        rtb.RevoluteDH(d=0.500, a=0.200, alpha=-np.pi/2),
        rtb.RevoluteDH(d=0.000, a=0.800, alpha=0),
        rtb.RevoluteDH(d=0.000, a=1.000, alpha=0),
        rtb.RevoluteDH(d=1.200, a=0.150, alpha=-np.pi/2),
        rtb.RevoluteDH(d=0.000, a=0.000, alpha=np.pi/2),
        rtb.RevoluteDH(d=0.150, a=0.000, alpha=0),
    ]
    return rtb.DHRobot(L, name='IRB5400', manufacturer='ABB')


# ============================================
# 逆运动学
# ============================================

def solve_ik(robot, path):
    print("逆运动学求解中...")
    q_traj = []
    failed = 0
    q_seed = np.array([0, -0.3, 0.3, 0, 0.5, 0])
    for i, (x, y, z, color) in enumerate(path):
        T = SE3(x/1000, y/1000, z/1000) * SE3.Rx(np.pi)
        try:
            sol = robot.ikine_LM(T, q0=q_seed)
            if sol.success:
                q_traj.append(sol.q)
                q_seed = sol.q
            else:
                q_traj.append(q_seed)
                failed += 1
        except:
            q_traj.append(q_seed)
            failed += 1
    print(f"  成功 {len(q_traj)-failed}/{len(q_traj)}")
    return q_traj


# ============================================
# 关节位置计算 (用 DH 参数手算, 兼容性最好)
# ============================================

def joint_positions(robot, q):
    """返回 6 个关节和末端在世界坐标系的位置 (m)"""
    positions = [np.array([0, 0, 0])]  # 基座
    T = np.eye(4)
    for j, link in enumerate(robot.links):
        d = link.d
        a = link.a
        alpha = link.alpha
        offset = link.offset if hasattr(link, 'offset') else 0
        theta = q[j] + offset
        ct, st = np.cos(theta), np.sin(theta)
        ca, sa = np.cos(alpha), np.sin(alpha)
        A = np.array([
            [ct, -st*ca,  st*sa, a*ct],
            [st,  ct*ca, -ct*sa, a*st],
            [0,   sa,     ca,    d],
            [0,   0,      0,     1]
        ])
        T = T @ A
        positions.append(T[:3, 3].copy())
    return positions


# ============================================
# 动画主程序
# ============================================

def animate():
    print("=" * 60)
    print("  IRB5400 喷涂动画生成")
    print("=" * 60)

    # 1. 准备数据
    path, pipe_info = generate_paint_path()
    pipe_cx, pipe_cy, pipe_cz, pipe_r, pipe_l = pipe_info

    robot = create_irb5400()
    q_traj = solve_ik(robot, path)

    # 2. 抽帧 (453 帧太多, 抽到 120 帧, 加快生成速度)
    target_frames = 120
    step = max(1, len(q_traj) // target_frames)
    q_frames = q_traj[::step]
    if len(q_frames) > target_frames:
        q_frames = q_frames[:target_frames]

    print(f"\n动画总帧数: {len(q_frames)}")

    # 3. 画布
    fig = plt.figure(figsize=(12, 9))
    ax = fig.add_subplot(111, projection='3d')

    color_map = {'red': '#e74c3c', 'blue': '#3498db', 'yellow': '#f1c40f'}

    # 4. 画管道 (静态, 一开始就画好)
    theta = np.linspace(0, 2*np.pi, 30)
    z_pipe = np.linspace(pipe_cz - pipe_l/2, pipe_cz + pipe_l/2, 30)
    T_grid, Z_grid = np.meshgrid(theta, z_pipe)
    Xp = pipe_cx + pipe_r * np.cos(T_grid)
    Yp = pipe_cy + pipe_r * np.sin(T_grid)
    ax.plot_surface(Xp, Yp, Z_grid, alpha=0.15, color='lightgray', edgecolor='gray', linewidth=0.2)

    # 5. 画完整喷涂路径 (灰色, 显示全貌)
    xs_all = [p[0] for p in path]
    ys_all = [p[1] for p in path]
    zs_all = [p[2] for p in path]
    ax.plot(xs_all, ys_all, zs_all, '--', color='gray', linewidth=0.5, alpha=0.4, label='Full path')

    # 6. 动态元素 (每帧更新)
    # 6a. 已喷涂部分 (累加, 越走越长)
    painted_line, = ax.plot([], [], [], '-', color='gray', linewidth=2, alpha=0.6, label='Painted')
    # 6b. 机器人当前姿态
    robot_line, = ax.plot([], [], [], 'o-', color='#2c3e50', linewidth=2, markersize=6, label='IRB5400')
    # 6c. 喷枪位置 (末端)
    gun_point, = ax.plot([], [], [], '*', color='red', markersize=15, label='Spray gun')
    # 6d. 当前喷涂颜色 (从喷枪处喷出的小区域)
    spray_cloud, = ax.plot([], [], [], 'o', color='red', markersize=8, alpha=0.7)

    ax.set_xlabel('X (mm)', fontsize=10)
    ax.set_ylabel('Y (mm)', fontsize=10)
    ax.set_zlabel('Z (mm)', fontsize=10)
    ax.set_title('IRB5400 Paint Simulation (Animated)', fontsize=12, fontweight='bold')
    ax.legend(loc='upper left', fontsize=9)

    # 视角: 45度角, 看得清
    ax.view_init(elev=20, azim=45)
    ax.set_xlim(-300, 500)
    ax.set_ylim(800, 1700)
    ax.set_zlim(0, 1900)

    # 7. 动画更新函数
    painted_x, painted_y, painted_z = [], [], []

    def update(frame_idx):
        nonlocal painted_x, painted_y, painted_z
        q = q_frames[frame_idx]
        idx_real = frame_idx * step
        if idx_real >= len(path):
            idx_real = len(path) - 1

        # 7a. 累加已喷涂点
        # 用 1/3 的步长, 让"已喷涂"看起来平滑
        for j in range(max(0, idx_real - 5), idx_real + 1):
            if j < len(path):
                p = path[j]
                painted_x.append(p[0])
                painted_y.append(p[1])
                painted_z.append(p[2])

        painted_line.set_data(painted_x, painted_y)
        painted_line.set_3d_properties(painted_z)

        # 7b. 画机器人当前姿态
        positions = joint_positions(robot, q)
        xs = [p[0]*1000 for p in positions]  # m -> mm
        ys = [p[1]*1000 for p in positions]
        zs = [p[2]*1000 for p in positions]
        robot_line.set_data(xs, ys)
        robot_line.set_3d_properties(zs)

        # 7c. 喷枪位置
        gun_x, gun_y, gun_z = xs[-1], ys[-1], zs[-1]
        gun_point.set_data([gun_x], [gun_y])
        gun_point.set_3d_properties([gun_z])

        # 7d. 当前喷涂颜色
        current_color = path[min(idx_real, len(path)-1)][3]
        spray_cloud.set_color(color_map[current_color])
        spray_cloud.set_data([gun_x], [gun_y])
        spray_cloud.set_3d_properties([gun_z])

        # 标题
        progress = (frame_idx + 1) / len(q_frames) * 100
        ax.set_title(f'IRB5400 Painting  |  Color: {current_color.upper()}  |  Progress: {progress:.0f}%',
                     fontsize=12, fontweight='bold')

        return painted_line, robot_line, gun_point, spray_cloud

    # 8. 创建动画
    print("\n正在生成动画 (大约 30-60 秒)...")
    anim = FuncAnimation(fig, update, frames=len(q_frames),
                         interval=100, blit=False, repeat=True)

    # 9. 保存为 GIF
    out_gif = "irb5400_painting.gif"
    try:
        writer = PillowWriter(fps=15)
        anim.save(out_gif, writer=writer, dpi=80)
        print(f"\n✓ 动画已保存: {out_gif}")
        print(f"  帧数: {len(q_frames)}")
        print(f"  帧率: 15 fps")
        print(f"  时长: {len(q_frames)/15:.1f} 秒")
    except Exception as e:
        print(f"\n⚠ GIF 保存失败: {e}")
        print("  尝试保存为 MP4...")
        try:
            anim.save("irb5400_painting.mp4", writer='ffmpeg', dpi=80)
            print("  ✓ MP4 已保存")
        except Exception as e2:
            print(f"  MP4 也失败: {e2}")

    plt.close(fig)
    print("\n打开方式:")
    print(f"  - 双击文件: {out_gif}")
    print(f"  - 或拖到浏览器")
    print(f"  - 或用图片查看器打开")


if __name__ == "__main__":
    animate()
