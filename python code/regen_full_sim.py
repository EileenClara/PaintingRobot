import sys
import io
import math
import numpy as np

if sys.platform == 'win32':
    sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8', errors='replace')

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import roboticstoolbox as rtb
from spatialmath import SE3


def generate_paint_path():
    PIPE_LENGTH = 1500.0
    PIPE_RADIUS = 100.0
    PIPE_CX, PIPE_CY, PIPE_CZ = 0, 1200, 800
    GUN_OFFSET = 100.0
    HELIX_PITCH = 60.0
    R_gun = PIPE_RADIUS + GUN_OFFSET
    z_start = PIPE_CZ - PIPE_LENGTH / 2
    path = []
    for ci, color in enumerate(['red', 'blue', 'yellow']):
        z0 = z_start + ci * 500
        z1 = z0 + 500
        n_revs = 500 / HELIX_PITCH
        n_pts = max(2, int(n_revs * 18))
        for i in range(n_pts + 1):
            t = i / n_pts
            angle = 2 * math.pi * n_revs * t + ci * math.pi / 3
            z = z0 + (z1 - z0) * t
            x = PIPE_CX + R_gun * math.cos(angle)
            y = PIPE_CY + R_gun * math.sin(angle)
            path.append((x, y, z, color))
    return path, (PIPE_CX, PIPE_CY, PIPE_CZ, PIPE_RADIUS, PIPE_LENGTH)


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


def solve_ik(robot, path):
    q_traj = []
    q_seed = np.array([0, -0.3, 0.3, 0, 0.5, 0])
    for x, y, z, _ in path:
        T = SE3(x/1000, y/1000, z/1000) * SE3.Rx(np.pi)
        try:
            sol = robot.ikine_LM(T, q0=q_seed)
            if sol.success:
                q_traj.append(sol.q)
                q_seed = sol.q
            else:
                q_traj.append(q_seed)
        except:
            q_traj.append(q_seed)
    return q_traj


def joint_positions(robot, q):
    positions = [np.array([0, 0, 0])]
    T = np.eye(4)
    for j, link in enumerate(robot.links):
        d, a, alpha = link.d, link.a, link.alpha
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


# 主程序
path, pipe_info = generate_paint_path()
pipe_cx, pipe_cy, pipe_cz, pipe_r, pipe_l = pipe_info

robot = create_irb5400()
q_traj = solve_ik(robot, path)
print(f"IK 求解完成, 共 {len(q_traj)} 个关节序列")

# 单独创建图 (不与其他脚本共享 figure)
fig = plt.figure(figsize=(12, 10))
ax = fig.add_subplot(111, projection='3d')

# 画管道
theta = np.linspace(0, 2*np.pi, 30)
z_pipe = np.linspace(pipe_cz - pipe_l/2, pipe_cz + pipe_l/2, 30)
T_grid, Z_grid = np.meshgrid(theta, z_pipe)
Xp = pipe_cx + pipe_r * np.cos(T_grid)
Yp = pipe_cy + pipe_r * np.sin(T_grid)
ax.plot_surface(Xp, Yp, Z_grid, alpha=0.15, color='lightgray', edgecolor='gray', linewidth=0.2)

# 画喷涂路径 (彩色)
color_map = {'red': '#e74c3c', 'blue': '#3498db', 'yellow': '#f1c40f'}
for color in ['red', 'blue', 'yellow']:
    cps = [(x, y, z) for x, y, z, c in path if c == color]
    if cps:
        xs = [p[0] for p in cps]
        ys = [p[1] for p in cps]
        zs = [p[2] for p in cps]
        ax.plot(xs, ys, zs, 'o', color=color_map[color], markersize=1.5, alpha=0.4, label=f'{color} path')

# 画机器人在 5 个关键姿态
sample_indices = [0, len(q_traj)//4, len(q_traj)//2, 3*len(q_traj)//4, len(q_traj)-1]
colors_idx = ['#e74c3c', '#3498db', '#27ae60', '#e67e22', '#9b59b6']
for idx, col in zip(sample_indices, colors_idx):
    q = q_traj[idx]
    positions = joint_positions(robot, q)
    xs = [p[0]*1000 for p in positions]
    ys = [p[1]*1000 for p in positions]
    zs = [p[2]*1000 for p in positions]
    ax.plot(xs, ys, zs, 'o-', color=col, linewidth=2.5, markersize=6, alpha=0.8,
            label=f't={idx/len(q_traj):.0%}', markerfacecolor='white', markeredgewidth=1.5)

# 标记基座
ax.plot([0], [0], [0], 'ks', markersize=12, label='Base')

ax.set_xlabel('X (mm)', fontsize=11)
ax.set_ylabel('Y (mm)', fontsize=11)
ax.set_zlabel('Z (mm)', fontsize=11)
ax.set_title('IRB5400 5 Key Poses During Painting\n(red=0%, blue=25%, green=50%, orange=75%, purple=100%)',
             fontsize=12, fontweight='bold')
ax.legend(loc='upper left', fontsize=9)
ax.view_init(elev=20, azim=45)

# 保存
plt.tight_layout()
plt.savefig('irb5400_simulation_full.png', dpi=100, bbox_inches='tight')
plt.close(fig)

import os
size = os.path.getsize('irb5400_simulation_full.png')
print(f"已重新生成 irb5400_simulation_full.png ({size/1024:.1f} KB)")
