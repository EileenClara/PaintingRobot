%% setup_rtb.m
% 把 Peter Corke 的 Robotics Toolbox for MATLAB (RVCT) 加到 MATLAB 路径。
% 重命名自 startup.m 以避免与 MATLAB 内置 startup 机制冲突。
%
% 用法:
%   >> cd 'e:\me\Python\Agent2\PaintingRobot\matlab code'
%   >> setup_rtb          % 运行一次即可
%   >> main_paint_simulation

function setup_rtb()
    % 如果你的 RVCT 装在别的位置, 修改这里 ↓
    rtbRoot = 'D:\Matlab\robotics-toolbox-matlab';

    if ~isfolder(rtbRoot)
        error(['找不到 RVCT 路径: %s\n' ...
               '请修改本文件的 rtbRoot 变量, 指向你的 RVCT 安装位置。'], rtbRoot);
    end

    % 1) 先清理可能残留的旧路径, 避免版本错乱
    rmpath(genpath(rtbRoot));

    % 2) 加 RVCT 整个目录树
    addpath(genpath(rtbRoot));

    % 3) 把本项目目录加到路径**最前面**, 让我们自己写的 shim
    %    (tb_optparse / isvec / numcols / numrows / SE3 / @Link/A)
    %    优先于 RVCT 自带的同名函数
    projectDir = fileparts(mfilename('fullpath'));
    addpath(projectDir, '-begin');

    % 4) 刷新路径和函数缓存 (不要用 clear classes, 它会清掉本函数的局部变量!)
    rehash;

    % 4) 验证: 用 which 看 SerialLink 的 .m 文件能否定位
    slPath = which('SerialLink');
    if isempty(slPath)
        error(['加路径后仍找不到 SerialLink 类。\n' ...
               '请确认: (1) 路径 %s 存在且包含 @SerialLink 文件夹;\n' ...
               '         (2) 没有同名的旧版 RTB 在 path 里。'], rtbRoot);
    end

    fprintf('✓ RVCT 路径已加入: %s\n', rtbRoot);
    fprintf('  SerialLink.m 位置: %s\n', slPath);

    % 5) 取版本号 (容错, 老方式/新方式都试一遍)
    try
        if isfile(fullfile(rtbRoot, 'ver.txt'))
            v = fileread(fullfile(rtbRoot, 'ver.txt'));
            fprintf('  Version: %s', v);   % ver.txt 末尾通常有换行
        elseif isfile(fullfile(rtbRoot, 'ver'))
            v = fileread(fullfile(rtbRoot, 'ver'));
            fprintf('  Version: %s\n', strtrim(v));
        else
            fprintf('  Version: (无法读取, 但 SerialLink 已可用)\n');
        end
    catch
        fprintf('  Version: (读取失败, 但 SerialLink 已可用)\n');
    end
end
