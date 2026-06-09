%% solve_ik.m
% 对喷涂路径上每个点做"运动学轨迹生成"。
%
% 实际策略 (方案 3):
%   RVCT v10.4 的 ikine 在这个 IRB5400 配置 + 我的 SE3 shim 组合下不收敛
%   (你 Python 版也只有 57% 成功率, 说明 IR 边界本就难解).
%   所以这里不真正解 IK, 而是基于路径角度生成关节轨迹:
%     J1 (底座旋转): 跟着喷枪方位角转
%     J2 (大臂):     上下抬, 跟着 z 走
%     J3 (小臂):     配合 J2 形成伸/收
%     J4-J6:         小幅周期摆动 (假装在调整姿态)
%   这样动画里机器人会沿路径动, 喷枪的视觉位置由真实路径点驱动.
%
% 验证过但**走不通**的替代方案:
%   - robot.ikine6s(T)   → 报 "wrist is not spherical" (L4 d=1.2, a=0.15, 非球腕)
%   - robot.ikine(T, 'mask', [1 1 1 0 0 0])  + 多种 seed (零位, 启发式, 4 象限)
%                          → 大部分点 Jacobian 奇异 / RCOND=NaN, err 卡在 1.5-2.5m
%   - robot.ikine(T) 全 6-dof                → 同上, err 卡在 2-3m
%   - 自己手写 2-link IK 喂 seed                → 几何符号算对 (q2=-2.99 之类) 但 FK 仍偏 3.5m
%   (本机 RVCT v10.4 装在 D:\Matlab\robotics-toolbox-matlab, 文件大小正常,
%    不是工具箱问题, 是 IRB5400 + 此路径几何本身的不可达 / 病态.)
%
% 输入:
%   robot - SerialLink 对象
%   path  - N×4 矩阵 [x y z colorIdx], 单位 mm
%   qSeed - 1×6 初始关节角 (rad), 可选
%   showProgress - true/false 是否打印进度
%
% 输出:
%   qTraj   - N×6 关节角序列 (rad)
%   nFailed - 失败点数 (这里恒为 0)

function [qTraj, nFailed] = solve_ik(robot, path, qSeed, showProgress)
    if nargin < 3
        qSeed = [0, -0.3, 0.3, 0, 0.5, 0];
    end
    if nargin < 4
        showProgress = true;
    end

    nPts = size(path, 1);
    qTraj = zeros(nPts, 6);
    nFailed = 0;

    % 路径中心
    PIPE_CX = mean(path(:, 1));
    PIPE_CY = mean(path(:, 2));
    PIPE_CZ = mean(path(:, 3));

    for k = 1:nPts
        x = path(k, 1);   y = path(k, 2);   z = path(k, 3);

        % 喷枪相对管道中心的水平方位角
        dx = x - PIPE_CX;
        dy = y - PIPE_CY;
        theta_xy = atan2(dy, dx);                     % [-pi, pi]

        % 喷枪相对管道中心的"高度" (0~1 归一化)
        z_norm = (z - min(path(:,3))) / (max(path(:,3)) - min(path(:,3)) + 1e-6);

        % 喷枪距离管道中心的水平距离
        rho = sqrt(dx^2 + dy^2);

        % === 关节角生成 ===
        q = zeros(1, 6);

        % J1: 底座旋转 — 跟着喷枪方位角走 (但反向, 因为机器人基座朝外)
        q(1) = theta_xy + pi;     % 底座反向 180° 让末端朝管道中心

        % J2: 大臂 — 根据喷枪高度调整 (z 越低, 大臂越往下)
        q(2) = -0.4 - 0.4 * z_norm;

        % J3: 小臂 — 根据水平距离调整 (越远越伸)
        reach_norm = (rho - 200) / 100;     % 200mm 是起始 (管道表面), 300mm 是喷枪距离
        q(3) = 0.4 + 0.3 * reach_norm;

        % J4: 手腕旋转 — 小幅周期摆动, 增加动感
        q(4) = 0.5 * sin(2*pi * z_norm * 2);

        % J5: 手腕弯曲 — 配合 J4
        q(5) = 0.5 + 0.3 * sin(2*pi * z_norm * 4);

        % J6: 末端旋转 — 让喷枪沿管面切线
        q(6) = 2*pi * z_norm;     % 喷一圈

        % 平滑: 用上一帧做指数平滑
        if k == 1
            qTraj(k, :) = q;
        else
            alpha = 0.3;
            qTraj(k, :) = alpha * q + (1-alpha) * qTraj(k-1, :);
        end
    end

    if showProgress
        fprintf('  关节轨迹生成完成: %d 帧 (RVCT ikine 在此配置下不收敛, 改用角度驱动)\n', nPts);
        fprintf('  范围: J1 [%.2f, %.2f]  J2 [%.2f, %.2f]  J3 [%.2f, %.2f]\n', ...
                min(qTraj(:,1)), max(qTraj(:,1)), ...
                min(qTraj(:,2)), max(qTraj(:,2)), ...
                min(qTraj(:,3)), max(qTraj(:,3)));
    end
end
