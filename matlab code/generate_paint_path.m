%% generate_paint_path.m
% 生成 1500mm × 200mm 管道上的螺旋喷涂路径 (3 种颜色分区)。
% 与 Python 版 generate_paint_path() 完全等价。
%
% 输出:
%   path       - N×4 矩阵 [x y z colorIdx], 单位 mm, colorIdx ∈ {1,2,3}
%   pipe       - 1×5 向量 [cx cy cz radius length]
%   colorNames - 3×1 cell {'red','blue','yellow'}

function [path, pipe, colorNames] = generate_paint_path()
    PIPE_LENGTH   = 1500.0;
    PIPE_RADIUS   = 100.0;
    PIPE_CX       = 0;
    PIPE_CY       = 1200;
    PIPE_CZ       = 800;
    GUN_OFFSET    = 100.0;
    HELIX_PITCH   = 60.0;        % 螺旋间距 (mm/转)
    PTS_PER_REV   = 18;          % 仿真用 18 点/转 (原生成器用 36)

    R_gun  = PIPE_RADIUS + GUN_OFFSET;
    zStart = PIPE_CZ - PIPE_LENGTH/2;

    colorNames = {'red', 'blue', 'yellow'};
    path = zeros(0, 4);

    for ci = 0:2
        z0 = zStart + ci * 500;
        z1 = z0 + 500;
        segLen = z1 - z0;
        nRevs = segLen / HELIX_PITCH;
        nPts  = max(2, round(nRevs * PTS_PER_REV));

        for i = 0:nPts
            t = i / nPts;
            angle = 2*pi * nRevs * t + ci * pi/3;     % 三段起始角错开
            z = z0 + (z1 - z0) * t;
            x = PIPE_CX + R_gun * cos(angle);
            y = PIPE_CY + R_gun * sin(angle);
            path(end+1, :) = [x, y, z, ci+1];         %#ok<AGROW>
        end
    end

    pipe = [PIPE_CX, PIPE_CY, PIPE_CZ, PIPE_RADIUS, PIPE_LENGTH];
end
