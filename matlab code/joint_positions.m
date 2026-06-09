%% joint_positions.m
% 局部函数: 给定 SerialLink + 关节角 q, 返回 (n+1)×3 矩阵, 每行是一个关节原点的世界坐标 (m)
% 与 Python 版的 joint_positions() 完全等价, 用于在自定义 3D 画布里画机器人骨架。

function positions = joint_positions(robot, q)
    positions = zeros(robot.n+1, 3);
    positions(1, :) = [0 0 0];     % 基座
    T = eye(4);
    for j = 1:robot.n
        link = robot.links(j);
        d     = link.d;
        a     = link.a;
        alpha = link.alpha;
        if isprop(link, 'offset'); offset = link.offset; else; offset = 0; end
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
