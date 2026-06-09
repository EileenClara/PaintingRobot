%% run_all.m
% 一键跑完整个喷涂机器人仿真。无需先手动 setup_rtb, 也不需要关心细节。
%
% 用法 (MATLAB 命令行):
%   >> cd 'e:\me\Python\Agent2\PaintingRobot\matlab code'
%   >> run_all
%
% 它会依次做:
%   1) 清空工作区
%   2) 加载 Peter Corke Robotics Toolbox 路径 (setup_rtb)
%   3) 跑端到端仿真 (main_paint_simulation):
%        - 弹出 teach 面板
%        - 生成 453 个三色路径点
%        - 逆运动学
%        - 画 4 子图静态仿真图
%        - 录 8 秒喷涂动画 (MP4)
%        - 生成 PaintPipe.mod
%
% 跑完在当前文件夹下会留下:
%   - irb5400_simulation_ml.png    静态仿真图
%   - irb5400_painting.mp4         喷涂动画
%   - PaintPipe.mod                RAPID 程序
%
% 想关掉某一步 (比如不录动画) 就编辑 main_paint_simulation.m 顶部开关。

clear; clc; close all;

fprintf('\n');
fprintf('╔══════════════════════════════════════════════════╗\n');
fprintf('║   IRB5400 喷涂机器人仿真 — MATLAB 一键运行          ║\n');
fprintf('╚══════════════════════════════════════════════════╝\n');

%% [1] 加载 RVCT
fprintf('\n[1/2] 加载 Robotics Toolbox...\n');
setup_rtb;

%% [2] 跑仿真
fprintf('\n[2/2] 跑端到端仿真 (teach + 静态图 + 动画 + RAPID)...\n');
fprintf('       提示: teach 窗口是非阻塞的, 主程序会继续跑。\n');
fprintf('              想快点跑就把 main_paint_simulation.m 里的 DO_TEACH 改成 false。\n\n');
main_paint_simulation();

fprintf('\n');
fprintf('╔══════════════════════════════════════════════════╗\n');
fprintf('║                    跑完啦 ✓                       ║\n');
fprintf('╚══════════════════════════════════════════════════╝\n');
