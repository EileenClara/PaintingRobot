function d = tr2delta(T0, T1)
%TR2DELTA shim — SE3 差分, 返回 6×1 向量 [dx dy dz drx dry drz]
%
% 兼容空间数学工具箱的 tr2delta: 输入可以是 4x4、SE3 数组, 输出是 6×N.

    if nargin < 2
        % 单参数模式: 返回 0
        d = zeros(6, 1);
        return;
    end

    if isa(T0, 'SE3'); T0 = T0.T; end
    if isa(T1, 'SE3'); T1 = T1.T; end

    % 相对变换
    T_rel = T1 / T0;   % 等价于 T0^{-1} * T1
    if isa(T_rel, 'SE3'); T_rel = T_rel.T; end

    t = T_rel(1:3, 4);
    R = T_rel(1:3, 1:3);

    % 轴角 → 旋转向量
    [theta, axis] = trlog(R);
    d = zeros(6, 1);
    d(1:3) = t;
    d(4:6) = axis * theta;
end

function [theta, axis] = trlog(R)
    tr = trace(R);
    cos_theta = (tr - 1) / 2;
    cos_theta = max(-1, min(1, cos_theta));
    theta = acos(cos_theta);
    if abs(theta) < 1e-9
        axis = [0; 0; 0];
        return;
    elseif abs(theta - pi) < 1e-6
        % theta = pi 的特殊处理
        axis = sqrt(max(diag(R)' + 1, 0)) / 2;
        axis = axis(:);
        if norm(axis) < 1e-9
            axis = [0; 0; 1];
        else
            axis = axis / norm(axis);
        end
        return;
    else
        axis = [R(3,2) - R(2,3);
                R(1,3) - R(3,1);
                R(2,1) - R(1,2)] / (2 * sin(theta));
    end
end
