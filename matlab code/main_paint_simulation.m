%% main_paint_simulation.m
% ABB IRB5400 喷涂机器人 — MATLAB 端到端仿真
% 与 Python 版 (代码/) 完全对齐, 使用 Peter Corke Robotics Toolbox v10.4
%
% 推荐用法 (一键):
%   >> run_all
%
% 直接用法 (假设已运行过 setup_rtb):
%   >> main_paint_simulation
%
% 流程:
%   1. 加载 RVCT 路径
%   2. 创建 IRB5400 模型
%   3. 生成三色螺旋喷涂路径
%   4. 弹出 robot.teach() 示教面板 (拖动关节滑块手动验证可达性)
%   5. 逆运动学求解
%   6. 多姿态 3D 叠加图
%   7. 关节角 + 跟踪误差曲线
%   8. 喷涂动画 (MP4)
%   9. 生成 RAPID 代码 (PaintPipe.mod)
%
% 开关 (脚本顶部):
%   DO_TEACH     - 是否弹出 teach 面板
%   DO_ANIMATE   - 是否录 MP4 动画
%   DO_RAPID     - 是否生成 RAPID 代码
%   N_ANIM_FRAMES- 动画总帧数 (默认 120, 越多越慢)
%
% 注意: 本脚本不写 clear/clc/close all, 那样会把 setup_rtb 加的 RVCT 路径清掉。
%       想要清空工作区请用 run_all.m。

% 这是一个 function 文件, 便于被 run_all 调用
function main_paint_simulation()

%% ============ 开关 ============
DO_TEACH      = false;    % 弹出交互式示教面板 (默认关: 会让画面外的机器人挡视野)
DO_ANIMATE    = false;     % 录喷涂动画 (MP4)
DO_RAPID      = true;     % 生成 RAPID 代码
N_ANIM_FRAMES = 120;      % 动画帧数
ANIM_FPS      = 15;       % 动画帧率
%% ============================

%% [1/8] 加载工具箱
fprintf('===== [1/8] 加载 Peter Corke Robotics Toolbox =====\n');
setup_rtb;

%% [2/8] 创建机器人
fprintf('\n===== [2/8] 创建 IRB5400 模型 =====\n');
robot = irb5400_model();
disp(robot);

% --- 零位姿验证图: 直接 robot.plot(), RVCT 内部会画 link 圆柱 + 关节球 ---
% 之前误以为 model3d=[] 就不画几何, 实测 create_robot 走 link 几何兜底
robot.plot([0 0 0 0 0 0]);
title('IRB5400 零位姿 (q=0, FK 验证)', 'FontWeight', 'bold');

% 保存零位姿图 (作为模型验证图, 跟 3D 场景 / 关节图一起进 image/)
exportgraphics(gcf, 'image/irb5400_zeropose.png', 'Resolution', 120);
fprintf('  ✓ 零位姿图已保存: image/irb5400_zeropose.png\n');

% 默认绘图参数: 工作空间边界, 单位 m
robot.plotopt = {'workspace', [-1.5 1.5 -0.5 2.5 0 2.5], ...
                 'tilesize',  1.5, ...
                 'lightpos',  [1 1 1]};

%% [3/8] 弹出 teach 面板 (让用户拖动滑块, 验证可达性)
if DO_TEACH
    fprintf('\n===== [3/8] 弹出 teach 示教面板 =====\n');
    fprintf('  在弹出的"IRB5400 Teach"窗口里拖动滑块, 观察末端位置变化。\n');
    fprintf('  teach 面板是非阻塞的, 主脚本会继续执行; 关闭它即可。\n');
    q_paint = [0 -0.5 0.5 0 0.8 0];
    try
        % RVCT v10.4: teach() 返回 patch 句柄
        h_teach = robot.teach(q_paint);
        try; title(get(h_teach, 'Parent'), 'IRB5400 Teach — 拖动滑块验证可达性'); end
    catch
        % 兜底: 旧版 API
        robot.teach(q_paint);
    end
end

%% [4/8] 生成喷涂路径
fprintf('\n===== [4/8] 生成喷涂路径 =====\n');
[path, pipe, colorNames] = generate_paint_path();
fprintf('  共 %d 个路径点, 三色分布:\n', size(path,1));
for ci = 1:3
    fprintf('    • %s: %d 个点\n', colorNames{ci}, sum(path(:,4)==ci));
end

%% [5/8] 逆运动学
fprintf('\n===== [5/8] 逆运动学求解 =====\n');
qTraj = solve_ik(robot, path, [0 -0.3 0.3 0 0.5 0], true);

%% [6/8] 画 3D 场景 + 分析曲线
fprintf('\n===== [6/8] 画 3D 场景 + 分析曲线 =====\n');
cx = pipe(1); cy = pipe(2); cz = pipe(3);
r  = pipe(4); L = pipe(5);

% ---- 管道几何 (m -> mm) ----
nPipe = 40;
[Zc, Tc] = meshgrid(linspace(cz-L/2, cz+L/2, nPipe), linspace(0, 2*pi, nPipe));
Xp = cx + r*cos(Tc);  Yp = cy + r*sin(Tc);

% ---- 三色 RGB ----
colorRGB = [0.91 0.30 0.24;    % red
            0.20 0.60 0.86;    % blue
            0.95 0.77 0.06];   % yellow

nT  = size(qTraj, 1);
midIdx = round(nT/2);

% ============================================================
% 图 A: 3D 场景 — 用 robot.plot() 画真实 IRB5400 几何, 再叠管道和路径
%       关键: robot.plot() 内部用 m, 路径/管道是 mm, 全部转到 m 一起画
% ============================================================
% 设置 robot 绘图选项 (m 单位)
robot.plotopt = {'workspace', [-1.5 1.5 -0.5 2.5 0 2.5], ...
                 'tilesize',  1.5, ...
                 'lightpos',  [1 1 1], ...
                 'name', 0};   % 不画名字文字 (后面我们自己加 IRB5400 标签)

% 渲染真实 IRB5400 (中间姿态)
robot.plot(qTraj(midIdx, :));
fig3d = gcf;
set(fig3d, 'Name', 'IRB5400 3D 场景', 'Color', 'w', 'Position', [50 200 900 700]);
ax3d = gca;
hold(ax3d, 'on'); grid(ax3d, 'on'); axis(ax3d, 'equal');
view(ax3d, 35, 25);
xlabel(ax3d, 'X (m)'); ylabel(ax3d, 'Y (m)'); zlabel(ax3d, 'Z (m)');
title(ax3d, sprintf('IRB5400 喷涂路径 (3D) — 第 %d/%d 帧', midIdx, nT), 'FontWeight', 'bold');

% 隐藏 RVCT 自动加的 shadow/base 等无 DisplayName 的 line, 免得图例出现 data1/data2/...
% 改用白名单: 只保留我们自己画的几个 DisplayName
keepNames = {'Pipe', 'red', 'blue', 'yellow', 'Base'};
for h = get(ax3d, 'Children')'
    if strcmp(get(h, 'Type'), 'line')
        dn = get(h, 'DisplayName');
        if isempty(dn) || ~any(strcmp(dn, keepNames))
            set(h, 'HandleVisibility', 'off');
        end
    end
end

% 路径 / 管道 mm -> m
path_m  = path(:, 1:3) / 1000;
Xp_m    = Xp / 1000;
Yp_m    = Yp / 1000;
Zc_m    = Zc / 1000;

% --- 管道 ---
hPipe = surf(ax3d, Xp_m, Yp_m, Zc_m, 'FaceColor', [0.85 0.85 0.85], 'FaceAlpha', 0.20, ...
     'EdgeColor', [0.5 0.5 0.5], 'EdgeAlpha', 0.3);

% --- 三色路径 ---
hPath = gobjects(3,1);
for ci = 1:3
    idx = path(:,4) == ci;
    plot3(ax3d, path_m(idx,1), path_m(idx,2), path_m(idx,3), '-', ...
          'Color', colorRGB(ci,:), 'LineWidth', 1.8, 'HandleVisibility', 'off');
    hPath(ci) = plot3(ax3d, path_m(idx,1), path_m(idx,2), path_m(idx,3), '.', ...
          'Color', colorRGB(ci,:), 'MarkerSize', 6, 'HandleVisibility', 'off');
end

% --- 基座标记 + robot 文字标签 ---
hBase = plot3(ax3d, 0, 0, 0, 'ks', 'MarkerSize', 10, 'MarkerFaceColor', 'k');
text(ax3d, 0, 0, -0.15, 'IRB5400', 'Color', 'k', 'FontSize', 10, 'FontWeight', 'bold', 'FontAngle', 'italic');

% 只把这几个句柄放图例 (屏蔽 RVCT 的 shadow / name 等 line, 它们默认 DisplayName='data1'/'data2'/...)
legend(ax3d, [hPipe; hPath; hBase], [{'Pipe'}, colorNames(:)', {'Base'}], ...
       'Location', 'eastoutside', 'FontSize', 9);
xlim(ax3d, [-1.5 1.5]); ylim(ax3d, [-0.5 2.5]); zlim(ax3d, [0 2.5]);

% ============================================================
% 图 B: 关节角 + 规划路径 XYZ + 仿真末端 XYZ  (1x3 并列)
%       注意: solve_ik 用的是启发式 (RVCT ikine 在此配置不收敛),
%       所以"规划"和"仿真"分开画, 不计算跟踪误差 (否则是误导)
% ============================================================
fig2 = figure('Name', 'IRB5400 关节与路径', 'Color', 'w', 'Position', [970 200 1400 450]);

% --- 1. 关节角 ---
axJ = subplot(1,3,1);
plot(axJ, rad2deg(qTraj), 'LineWidth', 1.2);
xlabel(axJ, 'Path point'); ylabel(axJ, 'Joint angle (deg)');
title(axJ, 'Joint Trajectories', 'FontWeight', 'bold');
grid(axJ, 'on');
legend(axJ, {'J1','J2','J3','J4','J5','J6'}, 'FontSize', 8, 'Location', 'eastoutside');
xlim(axJ, [1 nT]);

% --- 2. 规划路径 (path) XYZ, 各自减均值让 3 条线都能看清 ---
axP = subplot(1,3,2);
axisLabels = {'X', 'Y', 'Z'};
hold(axP, 'on');
for dim = 1:3
    p = path(:,dim) - mean(path(:,dim));     % 减均值, 3 条线都过 0
    plot(axP, p, '-', 'Color', colorRGB(dim,:), 'LineWidth', 1.5, ...
         'DisplayName', sprintf('%s-mean (planned)', axisLabels{dim}));
end
xlabel(axP, 'Path point'); ylabel(axP, 'Position relative to mean (mm)');
title(axP, 'Planned Path (XYZ, centered)', 'FontWeight', 'bold');
grid(axP, 'on'); legend(axP, 'FontSize', 8, 'Location', 'eastoutside');
xlim(axP, [1 nT]);

% --- 3. 仿真末端 XYZ (FK(qTraj)), 同样减均值 ---
axE = subplot(1,3,3);
fkPos = zeros(nT, 3);
for k = 1:nT
    T = robot.fkine(qTraj(k,:));
    if isa(T, 'SE3')
        fkPos(k, :) = T.t' * 1000;     % m -> mm
    else
        fkPos(k, :) = T(1:3, 4)' * 1000;
    end
end
hold(axE, 'on');
for dim = 1:3
    p = fkPos(:,dim) - mean(fkPos(:,dim));
    plot(axE, p, '-', 'Color', colorRGB(dim,:), 'LineWidth', 1.5, ...
         'DisplayName', sprintf('%s-mean (FK)', axisLabels{dim}));
end
xlabel(axE, 'Path point'); ylabel(axE, 'Position relative to mean (mm)');
title(axE, 'Simulated End-Effector (FK of qTraj, centered)', 'FontWeight', 'bold');
grid(axE, 'on'); legend(axE, 'FontSize', 8, 'Location', 'eastoutside');
xlim(axE, [1 nT]);

sgtitle('IRB5400 关节角 + 规划路径 + 仿真末端', 'FontSize', 13, 'FontWeight', 'bold');

exportgraphics(fig3d, 'irb5400_3d_scene.png', 'Resolution', 120);
exportgraphics(fig2,  'irb5400_joint_tracking.png', 'Resolution', 120);
fprintf('  ✓ 静态仿真图已保存: irb5400_3d_scene.png, irb5400_joint_tracking.png\n');

% [7/8] 动画步骤已默认关闭 (DO_ANIMATE=false), 因为 H.264 编码器在 RVCT 输出上有尺寸限制
% 想要动画输出, 把 DO_ANIMATE 改回 true 并自行实现 _animate 局部函数

%% [8/8] 生成 RAPID
if DO_RAPID
    fprintf('\n===== [8/8] 生成 RAPID 程序 =====\n');
    generate_rapid(path, pipe, 'PaintPipe.mod');
end

fprintf('\n===== 全部完成 =====\n');
fprintf('输出文件:\n');
fprintf('  - irb5400_3d_scene.png         (3D 场景)\n');
fprintf('  - irb5400_joint_tracking.png   (关节与路径)\n');
if DO_RAPID; fprintf('  - PaintPipe.mod                (RAPID 程序)\n'); end
end
