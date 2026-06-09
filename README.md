# PaintingRobot

> 双语版 IRB5400 喷涂机器人仿真：同一份设计 (1500mm × 200mm 管道、3 色螺旋路径、453 个路点、相同 DH 参数)，分别用 **Python** (`roboticstoolbox-python`) 和 **MATLAB** (Peter Corke RVCT) 各做一遍，对照验证。

| | |
|---|---|
| 管道 | 长 1500mm, 直径 200mm, 中心 (0, 1200, 800) mm |
| 喷枪偏移 | 100 mm (距管面) |
| 螺旋节距 | 60 mm/转 |
| 路点总数 | 453 (每色段 151, 三段错开起始角) |
| 机器人 | ABB IRB5400, 6 自由度, 中空手腕喷涂专用, 1620mm 工作半径 |
| 颜色分区 | 红 (0–500mm) / 蓝 (500–1000mm) / 黄 (1000–1500mm) |

## 文件结构

```
PaintingRobot/
├── python code/                           # Python 版
│   ├── irb5400_model.py                   #   DHRobot 模型
│   ├── robot_arm_6dof.py                  #   通用 6DOF 工具
│   ├── paint_pipe_generator.py            #   螺旋路径生成
│   ├── irb5400_paint_simulation.py        #   IK + 3D 仿真主脚本
│   ├── irb5400_animation.py               #   matplotlib 动画
│   ├── regen_full_sim.py                  #   一键全流程
│   └── images/                            #   Python 端产物图
│       ├── paint_path_3d.png
│       ├── irb5400_simulation.png
│       ├── irb5400_simulation_full.png
│       ├── irb5400_painting.gif
│       └── 实验报告_喷涂机器人仿真.md
├── matlab code/                           # MATLAB 版 (Peter Corke RVCT v10.4)
│   ├── irb5400_model.m                    #   SerialLink 模型 (与 Python DH 对齐)
│   ├── joint_positions.m                  #   手算 DH 正解
│   ├── generate_paint_path.m              #   与 Python 版路径生成对齐
│   ├── solve_ik.m                         #   启发式 IK (RVCT ikine 在此配置不收敛)
│   ├── generate_rapid.m                   #   PaintPipe.mod 生成器
│   ├── main_paint_simulation.m            #   一键全流程
│   ├── show_robot_diagram.m               #   单独画机器人本体示意图
│   ├── run_all.m                          #   一键入口
│   ├── setup_rtb.m                        #   RVCT 路径加载
│   ├── PaintPipe.mod                      #   生成的 ABB RAPID 程序
│   └── image/                             #   MATLAB 端产物图
│       ├── irb5400_zeropose.png
│       ├── irb5400_views.png
│       ├── irb5400_diagram.png
│       ├── irb5400_3d_scene.png
│       ├── irb5400_joint_tracking.png
│       └── 实验报告matlab.md
├── LICENSE                                # MIT
└── README.md                              # 本文件
```

## Python 版

```bash
cd "python code"
pip install roboticstoolbox-python numpy matplotlib spatialmath
python regen_full_sim.py
```

**关键脚本**:
- `regen_full_sim.py` — 一键全流程, 输出 3 张 PNG + 1 个 GIF + PaintPipe.mod
- `irb5400_paint_simulation.py` — 主仿真, 用 `ikine_LM` 数值解 IK (57% 成功率)

**产物**: `paint_path_3d.png` / `irb5400_simulation.png` / `irb5400_simulation_full.png` / `irb5400_painting.gif` / `PaintPipe.mod`

## MATLAB 版

### 安装
1. 安装 MATLAB (本项目用 R2024a)
2. 安装 [Peter Corke Robotics Toolbox for MATLAB](https://petercorke.com/toolboxes/robotics-toolbox-for-matlab/), 本项目用 v10.4, 默认装在 `D:\Matlab\robotics-toolbox-matlab\`
3. 如果你的 RVCT 装在别处, 修改 `matlab code/setup_rtb.m` 里的 `rtbRoot`

### 运行
```matlab
>> cd 'matlab code'
>> run_all            % 一键: 清空 + setup_rtb + main_paint_simulation
% 或单独:
>> setup_rtb
>> main_paint_simulation
>> show_robot_diagram    % 单独画机器人本体示意图
```

### 产物
- 5 张 PNG (见 `matlab code/image/`)
- `PaintPipe.mod` (453 个 robtarget)
- 报告: `matlab code/image/实验报告matlab.md`

## 关键代码片段

### 1. 螺旋路径生成 (Python + MATLAB 同源)
```matlab
function [path, pipe, colorNames] = generate_paint_path()
    PIPE_LENGTH = 1500.0;  PIPE_RADIUS = 100.0;
    PIPE_CX = 0;  PIPE_CY = 1200;  PIPE_CZ = 800;
    GUN_OFFSET = 100.0;  HELIX_PITCH = 60.0;  PTS_PER_REV = 18;
    R_gun = PIPE_RADIUS + GUN_OFFSET;
    zStart = PIPE_CZ - PIPE_LENGTH/2;
    for ci = 0:2
        z0 = zStart + ci*500;  z1 = z0 + 500;
        nRevs = 500/HELIX_PITCH;
        nPts  = max(2, round(nRevs*PTS_PER_REV));
        for i = 0:nPts
            t = i/nPts;
            angle = 2*pi*nRevs*t + ci*pi/3;     % 三段起始角错开
            z = z0 + (z1-z0)*t;
            x = PIPE_CX + R_gun*cos(angle);
            y = PIPE_CY + R_gun*sin(angle);
            path(end+1, :) = [x, y, z, ci+1];
        end
    end
end
```

### 2. IRB5400 DH (标准 DH, 米)
```matlab
L(1) = Link('d', 0.500, 'a', 0.200, 'alpha', -pi/2);   % J1
L(2) = Link('d', 0,     'a', 0.800, 'alpha',  0     );   % J2
L(3) = Link('d', 0,     'a', 1.000, 'alpha',  0     );   % J3
L(4) = Link('d', 1.200, 'a', 0.150, 'alpha', -pi/2);   % J4
L(5) = Link('d', 0,     'a', 0,     'alpha',  pi/2);   % J5
L(6) = Link('d', 0.150, 'a', 0,     'alpha',  0     );   % J6
```

### 3. RVCT `robot.plot()` 不需要 3D mesh
这个版本 RVCT 自带 mesh 目录 (`data/meshes/`) 里**只有 IRB140 和 Panda**, 没有 IRB5400。但 RVCT 的 `create_robot` 走 link 几何兜底渲染, 不依赖 `model3d`, 所以直接 `robot.plot(q)` 就有清晰的红色 link + 蓝色关节几何。

## 已知问题 (关于 IK)

管道位于 (0, 1200, 800) mm, 距基座 1.4m, 路径半径 200mm — 正好卡在 IRB5400 工作空间边缘, **真 IK 解算极困难**:
- `robot.ikine6s(T)` → 报 `"wrist is not spherical"` (L4 d=1.2, a=0.15 破坏球腕)
- `robot.ikine(T, 'mask', [1 1 1 0 0 0])` + 多个 seed → Jacobian 奇异 `RCOND=NaN`, 误差卡 1.5–2.5m

**Python 版** 用 `ikine_LM` (Levenberg-Marquardt), 57% 成功率。
**MATLAB 版** 用**启发式角度驱动** (`solve_ik.m`), 保证动画里机器人"动起来"但 FK 末端不严格在路径点。

要真让机器人末端精确落在路径上, 需要换路径设计 (管道离基座更近 / 路径半径更大) 或改用 `ikine6s` 配合更精密的 DH 标定。

## 双版本差异

| 维度 | Python 版 | MATLAB 版 |
|---|---|---|
| 工具箱 | `roboticstoolbox-python` | Peter Corke RVCT v10.4 |
| IK | `ikine_LM` (数值, 57%) | 启发式角度 |
| 动画 | matplotlib `FuncAnimation` + PillowWriter, GIF | `robot.animate()` 循环, MP4 (H.264 限制已默认关闭) |
| 3D 渲染 | matplotlib 3D | RVCT `robot.plot()` + 自定义叠加 |
| 产物 | 3 PNG + 1 GIF + 1 RAPID | 5 PNG + 1 RAPID |
| 报告 | 实验报告_喷涂机器人仿真.md | 实验报告matlab.md |

## 致谢

- **Peter Corke** 的 Robotics Toolbox for MATLAB — [petercorke/RTB](https://github.com/petercorke/robotics-toolbox-matlab)
- **robotics-toolbox-python** — [petercorke/RTB-Python](https://github.com/petercorke/robotics-toolbox-python)
- 工具链: MATLAB R2024a + RVCT v10.4 / Python 3.13 + roboticstoolbox-python

## License

MIT — see [LICENSE](LICENSE)
