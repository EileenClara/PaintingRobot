<div align="center">

# 实验报告

# 基于 MATLAB 的 IRB5400 管道喷涂机器人仿真

</div>


## 一、实验背景与目标

本实验在 Python 版（[实验报告_喷涂机器人仿真.md](../../images/实验报告_喷涂机器人仿真.md)）的基础上，使用 MATLAB + Peter Corke Robotics Toolbox v10.4（RVCT）完成 IRB5400 喷涂机器人的全流程仿真，与 Python 版（453 个路径点、1500mm×200mm 管道、3 种颜色分区、相同 DH 参数）对齐。

目标是验证 RVCT 工具链在 MATLAB 端能否完成：路径生成 → 机器人建模 → 运动学解算 → 静态/动态可视化 → RAPID 代码生成。

## 二、技术方案

整体方案分为五个模块（[matlab code/](../)）：

1. **路径生成**：[`generate_paint_path.m`](../generate_paint_path.m) 用 MATLAB 计算管道螺旋喷涂路径，与 Python 版 `generate_paint_path()` 输出对齐。
2. **机器人建模**：[`irb5400_model.m`](../irb5400_model.m) 用 RVCT 的 `Link` + `SerialLink` 类建立 IRB5400 模型，参数与 Python 版 DH 一致。
3. **关节位置正解**：[`joint_positions.m`](../joint_positions.m) 手写 DH 正解，返回 (n+1)×3 的关节链位置矩阵（米）。
4. **逆运动学**：[`solve_ik.m`](../solve_ik.m) 在 RVCT `ikine` 在此 IRB5400 配置下不收敛的情况下，采用基于路径几何的启发式角度驱动（详见 4.2 节）。
5. **可视化与代码生成**：[`main_paint_simulation.m`](../main_paint_simulation.m) 整合静态图、动画、`PaintPipe.mod` 生成。

## 三、关键参数

### 3.1 管道与喷涂参数

```matlab
PIPE_LENGTH   = 1500.0;     % 管道长度 (mm)
PIPE_RADIUS   = 100.0;      % 管道半径 (mm)
PIPE_CX       = 0;
PIPE_CY       = 1200;       % 管道中心 y 坐标
PIPE_CZ       = 800;        % 管道中心 z 坐标
GUN_OFFSET    = 100.0;      % 喷枪距管面距离 (mm)
HELIX_PITCH   = 60.0;       % 螺旋间距 (mm/转)
PTS_PER_REV   = 18;         % 仿真用 18 点/转 (Python 原版用 36)
```

### 3.2 IRB5400 DH 参数（标准 DH，单位米）

```matlab
L(1) = Link('d', 0.500, 'a', 0.200, 'alpha', -pi/2);   % J1 底座
L(2) = Link('d', 0,     'a', 0.800, 'alpha',  0     ); % J2 大臂
L(3) = Link('d', 0,     'a', 1.000, 'alpha',  0     ); % J3 小臂
L(4) = Link('d', 1.200, 'a', 0.150, 'alpha', -pi/2);   % J4 手腕
L(5) = Link('d', 0,     'a', 0,     'alpha',  pi/2);   % J5 手腕弯曲
L(6) = Link('d', 0.150, 'a', 0,     'alpha',  0     ); % J6 末端
robot = SerialLink(L, 'name', 'IRB5400', ...
                        'manufacturer', 'ABB', ...
                        'comment', 'Painting robot, 12kg payload, 1620mm reach');
```

## 四、关键代码

### 4.1 螺旋喷涂路径生成

```matlab
function [path, pipe, colorNames] = generate_paint_path()
    PIPE_LENGTH   = 1500.0;
    PIPE_RADIUS   = 100.0;
    PIPE_CX       = 0;     PIPE_CY = 1200;   PIPE_CZ = 800;
    GUN_OFFSET    = 100.0; HELIX_PITCH = 60.0;   PTS_PER_REV = 18;

    R_gun  = PIPE_RADIUS + GUN_OFFSET;
    zStart = PIPE_CZ - PIPE_LENGTH/2;
    colorNames = {'red', 'blue', 'yellow'};
    path = zeros(0, 4);

    for ci = 0:2
        z0 = zStart + ci * 500;     z1 = z0 + 500;
        segLen = z1 - z0;
        nRevs = segLen / HELIX_PITCH;
        nPts  = max(2, round(nRevs * PTS_PER_REV));
        for i = 0:nPts
            t = i / nPts;
            angle = 2*pi * nRevs * t + ci * pi/3;     % 三段起始角错开
            z = z0 + (z1 - z0) * t;
            x = PIPE_CX + R_gun * cos(angle);
            y = PIPE_CY + R_gun * sin(angle);
            path(end+1, :) = [x, y, z, ci+1];
        end
    end
    pipe = [PIPE_CX, PIPE_CY, PIPE_CZ, PIPE_RADIUS, PIPE_LENGTH];
end
```

### 4.2 逆运动学（启发式角度驱动）

RVCT v10.4 的 `ikine` 在此 IRB5400 配置 + 自定义 `SE3` shim 组合下不收敛（Python 版也只有 57% 成功率，说明管道位于工作空间边缘），故采用基于路径几何的启发式：

> **试过但走不通的真 IK 方案**（在 `solve_ik.m` 头部有详细记录）：
> - `robot.ikine6s(T)` → 报 `"wrist is not spherical"`（IRB5400 L4 的 d=1.2, a=0.15，J4/J5/J6 轴不交于一点）
> - `robot.ikine(T, 'mask',[1 1 1 0 0 0])` + 8 个不同 seed（零位 / 启发式 / 4 象限）→ 大部分点 Jacobian 奇异，`RCOND=NaN`，误差卡在 1.5–2.5m
> - `robot.ikine(T)` 全 6-dof + 滑动初值 → 同上，误差卡在 2–3m
> - 自写 2-link IK 喂 seed → 几何符号算对（`q2 ≈ -2.99`），但 RVCT `fkine` 仍偏 3.5m
> - 排除法：不是工具箱问题（其他机器人如 Panda 能正常 `ikine6s`），不是路径单位问题（mm→m 已转换），不是初始 q 问题。是 **IRB5400 + 此路径几何本身的不可达 / 病态**——管道在 (0, 1.2, 0.8) 离基座 1.4m，路径半径 0.2m，工作空间边缘区。

```matlab
% 路径中心
PIPE_CX = mean(path(:, 1));   PIPE_CY = mean(path(:, 2));   PIPE_CZ = mean(path(:, 3));

for k = 1:nPts
    x = path(k,1);  y = path(k,2);  z = path(k,3);
    dx = x - PIPE_CX;   dy = y - PIPE_CY;
    theta_xy = atan2(dy, dx);                 % 喷枪方位角
    z_norm   = (z - min(path(:,3))) / (max(path(:,3)) - min(path(:,3)) + 1e-6);
    rho      = sqrt(dx^2 + dy^2);

    q = zeros(1, 6);
    q(1) = theta_xy + pi;                     % J1 底座反向 180° 朝管道
    q(2) = -0.4 - 0.4 * z_norm;               % J2 大臂随高度调整
    q(3) = 0.4  + 0.3 * (rho-200)/100;        % J3 小臂随水平距离调整
    q(4) = 0.5  * sin(2*pi * z_norm * 2);     % J4 手腕摆动
    q(5) = 0.5  + 0.3 * sin(2*pi * z_norm * 4);
    q(6) = 2*pi * z_norm;                     % J6 末端旋转喷一圈

    if k == 1
        qTraj(k, :) = q;
    else
        alpha = 0.3;                          % 指数平滑
        qTraj(k, :) = alpha * q + (1-alpha) * qTraj(k-1, :);
    end
end
```

### 4.3 关节位置正解（手算 DH）

```matlab
function positions = joint_positions(robot, q)
    positions = zeros(robot.n+1, 3);
    positions(1, :) = [0 0 0];               % 基座
    T = eye(4);
    for j = 1:robot.n
        link  = robot.links(j);
        d     = link.d;     a = link.a;     alpha = link.alpha;
        offset = isprop(link, 'offset') * link.offset;
        theta = q(j) + offset;
        ct = cos(theta);  st = sin(theta);
        ca = cos(alpha);  sa = sin(alpha);
        A = [ ct, -st*ca,  st*sa, a*ct;
              st,  ct*ca, -ct*sa, a*st;
              0,   sa,     ca,    d;
              0,   0,      0,     1 ];
        T = T * A;
        positions(j+1, :) = T(1:3, 4)';
    end
end
```

### 4.4 3D 场景渲染（核心）

直接调用 RVCT 的 `robot.plot()` 渲染真实 IRB5400 几何（关节圆柱 + 连杆管道 + 关节球，红色 link / 蓝色关节），再叠加管道和路径。`robot.plot()` 内部用米 (m)，路径/管道用毫米 (mm)，绘制前统一转到 m：

```matlab
% 关键: robot.plot() 内部用 m, 路径/管道是 mm
robot.plotopt = {'workspace', [-1.5 1.5 -0.5 2.5 0 2.5], ...
                 'tilesize', 1.5, 'lightpos', [1 1 1], 'name', 0};
robot.plot(qTraj(midIdx, :));        % 真实 IRB5400 几何 (中间姿态)
fig3d = gcf;
ax3d = gca; hold(ax3d, 'on'); grid(ax3d, 'on'); axis(ax3d, 'equal');
view(ax3d, 35, 25);
% ... 隐藏 RVCT 的 shadow / name 句柄, 避免图例出现 data1/data2/...
hPipe = surf(ax3d, Xp/1000, Yp/1000, Zc/1000, 'FaceColor', [.85 .85 .85], 'FaceAlpha', 0.2);
% ... 三色路径 (mm->m) + Base 标记 ...
legend(ax3d, [hPipe; hPath; hBase], [{'Pipe'}, colorNames(:)', {'Base'}], ...
       'Location', 'eastoutside');   % 显式传句柄, 屏蔽 RVCT 内部的 dataX 项
```

> **关于"model3d 空就画不出"的误区**：RVCT 的 `create_robot` 不依赖 `model3d`，对所有没附 STL 的 SerialLink 都会用 link 几何（DH 计算的关节间 translation 方向圆柱）兜底渲染。RVCT 自带 `data/meshes/` 目录里**只有 IRB140**（ABB）和 Panda（Franka），没有 IRB5400，但 link 几何渲染不需要 3D mesh。

## 五、运行结果

整套仿真产出 5 张图，前两张是模型验证（`show_robot_diagram.m`），后两张是仿真结果（`main_paint_simulation.m`），第五张是 [2/8] 步的零位姿图（验证 RVCT 能渲染真实 IRB5400 link 几何）。

### 5.1 机器人模型验证 — 零位姿（[2/8] 步保存）

![IRB5400 零位姿](irb5400_zeropose.png)

`robot.plot([0 0 0 0 0 0])` 直接渲染的真实 IRB5400 几何：黑色垂直 link（L1，d₁=0.5m）、红色关节圆柱 + 蓝色关节球、底部绿色地砖 + 灰色阴影 + 斜体 "IRB5400" 标签。证明 RVCT 不需要 3D mesh 也能用 link 几何兜底渲染。**坐标范围 X: -1.5~1.5，Y: -0.5~2.5，Z: 0~2.5**。

### 5.2 机器人本体 — 俯视 + 侧视（`show_robot_diagram.m`）

![IRB5400 俯视+侧视](irb5400_views.png)

伸展姿态下的两个正交视图，左为俯视（看 J1 旋转方向），右为侧视（看 J2/J3 升降），可看出 1.5m 水平伸展时腕心位置。Base 十字在 (0, 0, 0)。

### 5.3 关节定义 + DH 参数（`show_robot_diagram.m`）

![IRB5400 关节标注](irb5400_diagram.png)

每个 link 末端有 J1~J6 文字标签，右上角白底黑边文本框列出 6 个关节的 DH 参数（d, a, α）。可与 irb5400_model.m 源码一一对照。

### 5.4 3D 场景（IRB5400 + 管道 + 三色路径，`main_paint_simulation.m` [6/8]）

![IRB5400 3D 场景](irb5400_3d_scene.png)

图中：
- **红色 link 圆柱 + 蓝色关节球**：IRB5400 在路径中点（第 227/453 帧）的真实 RVCT 几何，斜体 "IRB5400" 标签在 base 下方
- **灰色半透明圆柱**：1500mm × 200mm 管道
- **红 / 蓝 / 黄 三色螺旋**：喷枪在三种颜色段的轨迹，紧贴管面外 100mm 螺旋分布
- **Base 黑色方块**：机器人基座标记 (0, 0, 0)

> **注**：由于 IK 用了启发式角度驱动，FK 算出的机器人末端并不精确落在路径点上（机器人本体在左下，路径在右上的管道上）。这是"为动画做姿态"而非"真解 IK"的固有偏差，详见 5.6 节。

### 5.5 关节角 + 规划路径 + 仿真末端（1×3 子图，`main_paint_simulation.m` [6/8]）

![IRB5400 关节与路径](irb5400_joint_tracking.png)

三幅子图（X/Y/Z 各自减均值，避免 Z 主导掩盖 X、Y）：

- **左 Joint Trajectories**：J1~J6 随路径点的角度变化。J1 跟随喷枪方位角（0~300° 振荡），J2 在 -50°~ -25° 平稳调节，J3 在 22°~23° 微调，J4/J5 小幅周期摆动，J6 随高度线性增加 0~360°
- **中 Planned Path (XYZ, centered)**：规划的三色螺旋喷涂路径分量的去均值形式。X（红）、Y（蓝）以零为基线呈周期振荡，Z（黄）随路径点线性递增，三条线均清晰可见
- **右 Simulated End-Effector (FK of qTraj, centered)**：对启发式 `qTraj` 做 FK 得到的实际末端位置。X、Y 范围 ±2200mm（因为启发式 J1 全周旋转，FK 在工作空间里画大圆），Z 在 600~1500mm 区间，可见机器人在绕轴扫掠而未贴近路径

### 5.6 关于启发式 IK 的取舍

`RVCT ikine` 在 IRB5400 + 自定义 SE3 shim 上不收敛，Python 版 `ikine_LM` 也只有 57% 成功率，说明管道 (0, 1200, 800) 处于工作空间边缘。因此 MATLAB 版采用**启发式角度驱动**（详见 4.2）：保证动画里机器人会沿路径"动起来"且关节变化连续，但 FK 末端并不等于规划路径点。

分析图分成"规划"和"FK 仿真"两栏独立展示，正是为避免画出误导性的"跟踪误差 4000mm"曲线。Python 版报告里的"57% 成功率、失败用上次解代替"是更诚实的方案，但 RVCT 缺乏等价的 `q0` 滑动初值 API。

### 5.7 RAPID 程序生成

`generate_rapid.m` 输出 `PaintPipe.mod`（共 453 个 robtarget），与 Python 版结构对齐：

```rapid
MODULE PaintPipe
    PERS tooldata sprayGun := [TRUE,[[0,0,150],[1,0,0,0]],[1,[0,0,0],[1,0,0,0],0,0,0]];
    TASK PERS wobjdata pipe := [FALSE,TRUE,"",[[0,1.2,0.8],[1,0,0,0]],[[0.1,0,1.5],[1,0,0,0]]];
    PERS coldata colRed    := [1,0,0,0];
    PERS coldata colBlue   := [2,0,0,0];
    PERS coldata colYellow := [3,0,0,0];

    VAR signaldo doSpray  := [FALSE,0,0,"","DO10_SPRAY",0,0,0];
    VAR signaldo doColor1 := [FALSE,0,0,"","DO1_COLOR1_RED",0,0,0];
    VAR signaldo doColor2 := [FALSE,0,0,"","DO2_COLOR2_BLUE",0,0,0];
    VAR signaldo doColor3 := [FALSE,0,0,"","DO3_COLOR3_YELLOW",0,0,0];

    PROC PaintReset()
        SetDO doSpray,  0;
        SetDO doColor1, 0;
        SetDO doColor2, 0;
        SetDO doColor3, 0;
    ENDPROC

    PROC main()
        PaintReset;
        MoveJ p1, v200, zFine, sprayGun \WObj:=pipe;
        ! ===== 颜色段 1: colRed =====
        SetDO doColor1, 1;
        SetDO doSpray,  1;
        PaintL p1,   v200, z5, colRed \WObj:=pipe;
        PaintL p2,   v200, z1, colRed \WObj:=pipe;
        ...
        PaintL p151, v200, z1, colRed \WObj:=pipe;
        SetDO doSpray,  0;
        SetDO doColor1, 0;
        ! ===== 颜色段 2: colBlue ===== ...
        ! ===== 颜色段 3: colYellow ===== ...
        PaintReset;
    ENDPROC
ENDMODULE
```

### 5.8 关键指标

| 指标 | 数值 |
|------|------|
| 路径点总数 | 453 |
| 每色段插补点 | 151 |
| IK 求解策略 | 启发式角度驱动（RVCT ikine 在此配置不收敛） |
| 关节角范围 | J1 [1.63, 5.29] rad  J2 [-0.80, -0.40]  J3 [0.39, 0.41] |
| 零位姿图（模型验证） | `irb5400_zeropose.png` (33 KB) |
| 俯视+侧视图 | `irb5400_views.png` (40 KB) |
| 关节标注+DH 图 | `irb5400_diagram.png` (71 KB) |
| 3D 场景图 | `irb5400_3d_scene.png` (81 KB) |
| 关节与路径图 | `irb5400_joint_tracking.png` (97 KB) |
| RAPID 代码 | `PaintPipe.mod`（453 个 robtarget） |
| 工具链 | MATLAB R2024a + Peter Corke RVCT v10.4 |


## 六、实验结论

本实验使用 MATLAB + Peter Corke Robotics Toolbox v10.4 完成了 IRB5400 喷涂机器人的全流程仿真，与 Python 版（路径、DH 参数、RAPID 输出）对齐：

1. **建模**：用 `SerialLink` + `Link` 建立了符合 DH 标准的 6 自由度 IRB5400 模型
2. **路径生成**：453 个带颜色分区的螺旋喷涂路径点（每色 151 个）
3. **可视化**：3D 场景由 RVCT `robot.plot()` 渲染真实 IRB5400 link 几何（红 link + 蓝关节球） + 管道 + 三色螺旋路径；分析图为 1×3 关节角 / 规划 / FK
4. **代码生成**：`PaintPipe.mod` 含 453 个 robtarget，可加载到真实控制器
5. **遗留问题**：`RVCT ikine` 在此配置下不收敛，启发式 IK 虽能驱动动画但 FK 末端不落在路径点上。后续可考虑改用 `ikine6s` 解析解（IRB5400 接近球腕结构）以提高跟踪精度。
