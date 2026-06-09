import math
import os
import sys

# 修复 Windows 控制台 GBK 编码问题
if sys.platform == 'win32':
    sys.stdout.reconfigure(encoding='utf-8')

# ============================================
# 第一部分: 喷涂参数配置
# ============================================

# --- 管道几何参数 ---
PIPE_LENGTH = 1500.0       # 管道长度 (mm)
PIPE_DIAMETER = 200.0      # 管道直径 (mm)
PIPE_RADIUS = PIPE_DIAMETER / 2  # 管道半径 (mm)

# 管道在空间中的位置 (相对于机器人基座)
PIPE_CENTER_X = 0.0        # 管道轴线 X 坐标
PIPE_CENTER_Y = 800.0      # 管道轴线 Y 坐标 (离机器人基座的距离)
PIPE_CENTER_Z = 1000.0     # 管道轴线 Z 坐标 (高度)

# --- 喷涂工艺参数 ---
GUN_OFFSET = 100.0         # 喷枪尖端到管道表面的距离 (mm)
SPEED_PAINT = 200.0        # 喷涂速度 (mm/s)
SPEED_MOVE = 1000.0        # 移动(非喷涂)速度 (mm/s)
HELIX_PITCH = 30.0         # 螺旋每转前进距离 (mm) - 越小涂层越厚
POINTS_PER_REV = 36        # 每转的插补点数 - 越多越平滑
APPROACH_DIST = 200.0      # 接近点距离 (mm)

# --- 颜色分区 ---
COLOR_ZONES = [
    {"name": "red",    "io": 1, "start": 0,    "end": 500},
    {"name": "blue",   "io": 2, "start": 500,  "end": 1000},
    {"name": "yellow", "io": 3, "start": 1000, "end": 1500},
]

# --- 仿真用的工具重量 (可选) ---
TOOL_WEIGHT = 2.0          # 喷枪重量 kg
TOOL_COG = [0, 0, 100]     # 重心位置

# ============================================
# 第二部分: 四元数计算 (工具姿态)
# ============================================

def calc_quaternion_point_to_center(x, y, z, cx, cy, cz):
    """
    计算一个姿态四元数, 使工具 Z 轴指向 (cx, cy, cz)
    工具默认方向: Z 向上 (0, 0, 1)
    """
    # 工具到目标的方向
    dx, dy, dz = cx - x, cy - y, cz - z
    length = math.sqrt(dx*dx + dy*dy + dz*dz)
    if length < 1e-6:
        return (0.0, 0.0, 0.0, 1.0)
    dx, dy, dz = dx/length, dy/length, dz/length

    # 默认方向 Z 向上
    # 旋转轴 = cross((0,0,1), (dx,dy,dz)) = (dy, -dx, 0)
    # 旋转角 = arccos(dz)
    axis_x, axis_y, axis_z = dy, -dx, 0
    axis_len = math.sqrt(axis_x**2 + axis_y**2 + axis_z**2)
    if axis_len < 1e-6:
        # 同向或反向
        if dz > 0:
            return (0.0, 0.0, 0.0, 1.0)
        else:
            return (1.0, 0.0, 0.0, 0.0)  # 180度翻转
    axis_x, axis_y, axis_z = axis_x/axis_len, axis_y/axis_len, axis_z/axis_len

    angle = math.acos(max(-1, min(1, dz)))
    half = angle / 2
    sin_h = math.sin(half)
    return (axis_x*sin_h, axis_y*sin_h, axis_z*sin_h, math.cos(half))


# ============================================
# 第三部分: 路径点生成
# ============================================

def generate_paint_path():
    """
    生成喷涂路径, 返回 [(name, point), ...]
    point = (x, y, z, q1, q2, q3, q4)
    """
    path = []
    R_gun = PIPE_RADIUS + GUN_OFFSET  # 喷枪路径半径
    z_start_pipe = PIPE_CENTER_Z - PIPE_LENGTH / 2  # 管道起始 Z
    z_end_pipe = PIPE_CENTER_Z + PIPE_LENGTH / 2    # 管道结束 Z

    # 1. 起始安全点 (管道正上方)
    path.append(("pSafeStart", (
        PIPE_CENTER_X, PIPE_CENTER_Y,
        z_end_pipe + APPROACH_DIST,
        0, 0, 0, 1
    )))

    # 2. 接近首端 (管道首端外侧)
    path.append(("pApproach1", (
        PIPE_CENTER_X + R_gun, PIPE_CENTER_Y,
        z_start_pipe + 50,
        *calc_quaternion_point_to_center(
            PIPE_CENTER_X + R_gun, PIPE_CENTER_Y, z_start_pipe + 50,
            PIPE_CENTER_X, PIPE_CENTER_Y, z_start_pipe + 50)
    )))

    # 3. 三段喷涂 (每段一种颜色)
    for zi, zone in enumerate(COLOR_ZONES):
        seg_len = zone["end"] - zone["start"]
        n_revs = seg_len / HELIX_PITCH
        n_pts = max(2, int(n_revs * POINTS_PER_REV))
        z0 = z_start_pipe + zone["start"]
        z1 = z_start_pipe + zone["end"]
        # 起始角: 每段错开 90° 让搭接更均匀
        start_angle = zi * (math.pi / 2)

        # 3a. 喷涂起点 (进入喷涂)
        angle = start_angle
        x = PIPE_CENTER_X + R_gun * math.cos(angle)
        y = PIPE_CENTER_Y + R_gun * math.sin(angle)
        z = z0
        path.append((f"p{zone['name'].title()}Start", (
            x, y, z,
            *calc_quaternion_point_to_center(x, y, z, PIPE_CENTER_X, PIPE_CENTER_Y, z)
        )))

        # 3b. 螺旋喷涂路径
        for i in range(1, n_pts + 1):
            t = i / n_pts
            angle = start_angle + 2 * math.pi * n_revs * t
            z = z0 + (z1 - z0) * t
            x = PIPE_CENTER_X + R_gun * math.cos(angle)
            y = PIPE_CENTER_Y + R_gun * math.sin(angle)
            path.append((f"p{zone['name'].title()}_{i:03d}", (
                x, y, z,
                *calc_quaternion_point_to_center(x, y, z, PIPE_CENTER_X, PIPE_CENTER_Y, z)
            )))

        # 3c. 喷涂终点
        path.append((f"p{zone['name'].title()}End", (
            x, y, z,
            *calc_quaternion_point_to_center(x, y, z, PIPE_CENTER_X, PIPE_CENTER_Y, z)
        )))

    # 4. 回到安全位置
    path.append(("pSafeEnd", (
        PIPE_CENTER_X, PIPE_CENTER_Y,
        z_end_pipe + APPROACH_DIST,
        0, 0, 0, 1
    )))

    return path


# ============================================
# 第四部分: RAPID 代码生成
# ============================================

def generate_rapid_module(path):
    """生成完整的 RAPID 模块文本"""

    L = []
    L.append("""MODULE PaintPipe
    ! ============================================================
    ! 管道喷涂机器人程序 (IRB5400 / PaintWare)
    ! 喷涂对象: 管道 1500mm x 200mm
    ! 颜色: 红 0-500mm, 蓝 500-1000mm, 黄 1000-1500mm
    ! ============================================================

    ! -------- 工具数据: 喷枪 --------
    PERS tooldata sprayGun := [TRUE, [[0, 0, 150], [1, 0, 0, 0]], [2, [0, 0, 100], [1, 0, 0, 0], 0, 0, 0]];

    ! -------- 工件坐标: 管道 --------
    TASK PERS wobjdata pipe := [FALSE, TRUE, "", [[0, 800, 0], [1, 0, 0, 0]], [[0, 0, 0], [1, 0, 0, 0]]];

    ! -------- 速度数据 --------
    PERS speeddata vPaint := [200, 500, 5000, 1000];
    PERS speeddata vMove := [1000, 500, 5000, 1000];

    ! -------- Zone 数据 --------
    PERS zonedata zFine := [FALSE, 0, 0, 0, 0, 0, 0];
    PERS zonedata z5 := [TRUE, 5, 1.5, 5, 1.5, 30, 30];

    ! -------- 颜色数据 --------
    PERS coldata colRed := [1, 0, 0, 0];
    PERS coldata colBlue := [2, 0, 0, 0];
    PERS coldata colYellow := [3, 0, 0, 0];

    ! -------- I/O 信号定义 --------
    VAR signaldo doSpray := [FALSE, 0, 0, "", "DO10_SPRAY", 0, 0, 0];
    VAR signaldo doColor1 := [FALSE, 0, 0, "", "DO1_COLOR1_RED", 0, 0, 0];
    VAR signaldo doColor2 := [FALSE, 0, 0, "", "DO2_COLOR2_BLUE", 0, 0, 0];
    VAR signaldo doColor3 := [FALSE, 0, 0, "", "DO3_COLOR3_YELLOW", 0, 0, 0];

    ! -------- 路径点定义 --------""")

    # 输出每个 robtarget
    for name, pt in path:
        x, y, z, q1, q2, q3, q4 = pt
        L.append(
            f"    CONST robtarget {name} := "
            f"[[{x:8.2f}, {y:8.2f}, {z:8.2f}], "
            f"[{q1:7.4f}, {q2:7.4f}, {q3:7.4f}, {q4:7.4f}], "
            f"[-1, 0, 0, 0], "
            f"[9000, 9000, 9000, 9000, 9000, 9000, 9000, 9000]];"
        )

    L.append("""
    ! ============================================================
    ! 主程序
    ! ============================================================
    PROC main()
        ! 初始化
        PaintReset;
        ConfJ \\Off;
        ConfL \\Off;

        ! 移动到起始安全位置
        MoveJ pSafeStart, vMove, zFine, sprayGun \\WObj:=pipe;

        ! 接近喷涂起点
        MoveL pApproach1, vMove, z5, sprayGun \\WObj:=pipe;""")

    # 按段输出喷涂逻辑
    for zi, zone in enumerate(COLOR_ZONES):
        color = zone["name"]
        io = zone["io"]
        col_var = {"red": "colRed", "blue": "colBlue", "yellow": "colYellow"}[color]

        # 颜色切换 + 段头
        L.append(f"""
        ! ====================== 喷涂 {color.upper()} ({zone['start']}-{zone['end']}mm) ======================
        ! 切换颜色阀
        SetDO doColor1, {1 if io == 1 else 0};
        SetDO doColor2, {1 if io == 2 else 0};
        SetDO doColor3, {1 if io == 3 else 0};
        WaitTime 0.5;""")

        # 找到这个颜色的所有点
        color_names = [n for n, _ in path if n.startswith(f"p{color.title()}")]

        L.append(f"        ! 移动到 {color} 喷涂起点")
        L.append(f"        MoveL {color_names[0]}, vMove, z5, sprayGun \\WObj:=pipe;")
        L.append(f"        ! 打开喷枪")
        L.append(f"        SetDO doSpray, 1;")
        L.append(f"        ! 螺旋喷涂 {color} - {len(color_names)-2} 个插补点")
        for name in color_names[1:-1]:
            L.append(f"        PaintL {name}, vPaint, z5, sprayGun, {col_var} \\WObj:=pipe;")
        L.append(f"        ! 关闭喷枪")
        L.append(f"        SetDO doSpray, 0;")
        L.append(f"        ! 移动到 {color} 喷涂终点")
        L.append(f"        MoveL {color_names[-1]}, vMove, z5, sprayGun \\WObj:=pipe;")

    L.append("""
        ! 复位所有 I/O
        PaintReset;
        SetDO doColor1, 0;
        SetDO doColor2, 0;
        SetDO doColor3, 0;
        SetDO doSpray, 0;

        ! 回到安全位置
        MoveJ pSafeEnd, vMove, zFine, sprayGun \\WObj:=pipe;
    ENDPROC

ENDMODULE""")

    return "\n".join(L)


# ============================================
# 第五部分: 3D 可视化 (不需要 VC 也能看结果)
# ============================================

def visualize_3d(path):
    """用 matplotlib 画出 3D 路径图"""
    try:
        import matplotlib.pyplot as plt
        import numpy as np
    except ImportError:
        print("⚠ matplotlib 未安装, 跳过 3D 可视化")
        print("  安装方法: pip install matplotlib")
        return

    color_map = {"red": "#e74c3c", "blue": "#3498db", "yellow": "#f1c40f"}
    fig = plt.figure(figsize=(16, 8))

    # ---- 3D 视图 ----
    ax1 = fig.add_subplot(121, projection='3d')

    # 绘制管道
    theta = np.linspace(0, 2*np.pi, 50)
    z_arr = np.linspace(PIPE_CENTER_Z - PIPE_LENGTH/2, PIPE_CENTER_Z + PIPE_LENGTH/2, 50)
    T, Z = np.meshgrid(theta, z_arr)
    X = PIPE_CENTER_X + PIPE_RADIUS * np.cos(T)
    Y = PIPE_CENTER_Y + PIPE_RADIUS * np.sin(T)
    ax1.plot_surface(X, Y, Z, alpha=0.15, color='lightgray', edgecolor='gray', linewidth=0.2)

    # 绘制路径
    for name, pt in path:
        if name.startswith("pRed") or name.startswith("pBlue") or name.startswith("pYellow"):
            c = "red" if name.startswith("pRed") else ("blue" if name.startswith("pBlue") else "yellow")
            ax1.plot([pt[0]], [pt[1]], [pt[2]], 'o', color=color_map[c], markersize=2)

    # 绘制轨迹线
    for zone in COLOR_ZONES:
        c = zone["name"]
        cps = [pt for n, pt in path if n.startswith(f"p{c.title()}")]
        if cps:
            xs = [p[0] for p in cps]
            ys = [p[1] for p in cps]
            zs = [p[2] for p in cps]
            ax1.plot(xs, ys, zs, '-', color=color_map[c], linewidth=1.2, alpha=0.7, label=f'{c} path')

    # 标记安全点
    ax1.plot([path[0][1][0]], [path[0][1][1]], [path[0][1][2]], 'g^', markersize=12, label='Safe Start')
    ax1.plot([path[-1][1][0]], [path[-1][1][1]], [path[-1][1][2]], 'ks', markersize=10, label='Safe End')

    ax1.set_xlabel('X (mm)')
    ax1.set_ylabel('Y (mm)')
    ax1.set_zlabel('Z (mm)')
    ax1.set_title('Spray Path 3D View\n(Pipe + Helical Trajectories)')
    ax1.legend(loc='upper left', fontsize=8)
    ax1.view_init(elev=20, azim=45)

    # ---- 顶视图 + 展开图 ----
    ax2 = fig.add_subplot(122)
    # 绘制管道截面
    circle = plt.Circle((PIPE_CENTER_X, PIPE_CENTER_Y), PIPE_RADIUS,
                        color='gray', alpha=0.2, label='Pipe cross-section')
    ax2.add_patch(circle)
    circle_gun = plt.Circle((PIPE_CENTER_X, PIPE_CENTER_Y),
                            PIPE_RADIUS + GUN_OFFSET,
                            color='orange', alpha=0.1, linestyle='--', fill=False,
                            label='Spray path radius')
    ax2.add_patch(circle_gun)
    # 喷枪位置
    for zone in COLOR_ZONES:
        c = zone["name"]
        cps = [pt for n, pt in path if n.startswith(f"p{c.title()}") and "_" not in n[1:]]  # 只取数字编号点
        if cps:
            xs = [p[0] for p in cps]
            ys = [p[1] for p in cps]
            ax2.plot(xs, ys, 'o', color=color_map[c], markersize=2, alpha=0.5)
            ax2.plot(xs, ys, '-', color=color_map[c], linewidth=0.5)

    ax2.set_xlabel('X (mm)')
    ax2.set_ylabel('Y (mm)')
    ax2.set_aspect('equal')
    ax2.set_title('Top View (X-Y plane)\n(Spray gun position around pipe)')
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc='upper right', fontsize=8)

    plt.suptitle(f'Paint Pipe Generator - {PIPE_LENGTH}mm x {PIPE_DIAMETER}mm', fontsize=14, fontweight='bold')
    plt.tight_layout()

    out_png = "paint_path_3d.png"
    plt.savefig(out_png, dpi=100, bbox_inches='tight')
    print(f"✓ 3D 路径图已保存: {out_png}")
    try:
        plt.show()
    except:
        pass  # 无 GUI 时不报错


def print_path_table(path):
    """打印路径点表 (ASCII 概览)"""
    print("\n" + "=" * 80)
    print(f"{'#':>4} {'Name':<20} {'X (mm)':>10} {'Y (mm)':>10} {'Z (mm)':>10} {'颜色':>6}")
    print("-" * 80)
    for i, (name, pt) in enumerate(path):
        color = ""
        if name.startswith("pRed"):
            color = "红"
        elif name.startswith("pBlue"):
            color = "蓝"
        elif name.startswith("pYellow"):
            color = "黄"
        elif "Safe" in name:
            color = "安全"
        elif "Approach" in name:
            color = "接近"
        print(f"{i+1:>4} {name:<20} {pt[0]:>10.2f} {pt[1]:>10.2f} {pt[2]:>10.2f} {color:>6}")
    print("=" * 80)


# ============================================
# 第六部分: 主入口
# ============================================

if __name__ == "__main__":
    print("=" * 70)
    print("  管道喷涂机器人 RAPID 代码生成器")
    print("=" * 70)
    print(f"\n📐 管道规格: {PIPE_LENGTH}mm 长 × {PIPE_DIAMETER}mm 直径")
    print(f"🔫 喷枪偏移: {GUN_OFFSET}mm")
    print(f"🌀 螺旋间距: {HELIX_PITCH}mm/转 (越小涂层越厚)")
    print(f"⚡ 喷涂速度: {SPEED_PAINT} mm/s")
    print(f"🎨 颜色分区: {', '.join([z['name'] for z in COLOR_ZONES])}")

    # 1. 生成路径
    print("\n[1/4] 生成路径点...")
    path = generate_paint_path()
    print(f"      ✓ 共 {len(path)} 个路径点")

    # 2. 统计
    for zone in COLOR_ZONES:
        cnt = sum(1 for n, _ in path if n.startswith(f"p{zone['name'].title()}") and n[len(f"p{zone['name'].title()}"):].lstrip("_").isdigit() or any(c.isdigit() for c in n[len(f"p{zone['name'].title()}"):]))
        # 简化统计
        cnt2 = sum(1 for n, _ in path if zone['name'].lower() in n.lower() and n != f"p{zone['name'].title()}Start" and n != f"p{zone['name'].title()}End")
        print(f"      • {zone['name']:8s} ({zone['start']}-{zone['end']}mm): {cnt2} 个喷涂插补点")

    # 3. 生成 RAPID
    print("\n[2/4] 生成 RAPID 代码...")
    rapid = generate_rapid_module(path)
    out_mod = "PaintPipe.mod"
    with open(out_mod, "w", encoding="utf-8") as f:
        f.write(rapid)
    n_lines = len(rapid.splitlines())
    print(f"      ✓ 已保存: {out_mod}  ({n_lines} 行, {len(rapid)} 字节)")

    # 4. 打印路径表 (前 10 + 后 5)
    print_path_table(path[:10] + [("...", (0,0,0,0,0,0,0))] + path[-5:])

    # 5. 3D 可视化
    print("\n[3/4] 生成 3D 路径图...")
    visualize_3d(path)

    print("\n[4/4] ✓ 全部完成!")
    print("\n" + "=" * 70)
    print("📁 产出文件:")
    print(f"   1. {out_mod}        - RAPID 程序 (可直接加载到机器人)")
    print(f"   2. paint_path_3d.png - 3D 路径可视化图")
    print("\n🚀 接下来可以:")
    print("   • 用记事本打开 PaintPipe.mod 看代码")
    print("   • 用图片查看器打开 paint_path_3d.png 看路径")
    print("   • 等 VC 修好, 在 RobotStudio 加载 PaintPipe.mod 仿真")
    print("   • 或直接传到真实 IRB5400 控制器运行")
    print("=" * 70)
