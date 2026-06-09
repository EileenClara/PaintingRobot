%% irb5400_model.m
% 创建 ABB IRB5400 喷涂机器人 DH 模型。
%
% 与 Python 版 irb5400_model.py 完全等价 (标准 DH, 单位: 米)。
%
% 用法:
%   >> robot = irb5400_model();
%   >> robot   % 显示参数
%   >> robot.teach();   % 弹出可拖动示教面板 (用于手动验证工作空间)
%   >> q = [0 -0.5 0.5 0 0.8 0];
%   >> T = robot.fkine(q);
%   >> robot.plot(q);

function robot = irb5400_model()
    % Link 构造函数: Link([theta d a alpha], 'standard')
    %   对应 Python 的 rtb.RevoluteDH(d=..., a=..., alpha=..., qlim=...)
    %
    % IRB5400 关键参数:
    %   - 负载 12 kg
    %   - 工作半径 1620 mm
    %   - 中空手腕 (穿喷涂管路)
    %   - 6 自由度全旋转关节

    % RVCT v10.4: 矩阵简写形式 Link([d a alpha]) 已被删除, 必须用 name/value 对
    L(1) = Link('d', 0.500, 'a', 0.200, 'alpha', -pi/2);   % J1: 底座旋转
    L(2) = Link('d', 0,     'a', 0.800, 'alpha',  0     ); % J2: 大臂
    L(3) = Link('d', 0,     'a', 1.000, 'alpha',  0     ); % J3: 小臂 (平行连杆)
    L(4) = Link('d', 1.200, 'a', 0.150, 'alpha', -pi/2);   % J4: 手腕旋转
    L(5) = Link('d', 0,     'a', 0,     'alpha',  pi/2);   % J5: 手腕弯曲
    L(6) = Link('d', 0.150, 'a', 0,     'alpha',  0     ); % J6: 末端旋转

    % 关节限位 (与 Python 版对齐)
    L(1).qlim = [-pi,           pi];
    L(2).qlim = [-pi/2,         pi/2];
    L(3).qlim = [-pi,           pi];
    L(4).qlim = [-pi,           pi];
    L(5).qlim = [-pi,           pi];
    L(6).qlim = [-2*pi,         2*pi];

    robot = SerialLink(L, 'name', 'IRB5400', ...
                            'manufacturer', 'ABB', ...
                            'comment', 'Painting robot, 12kg payload, 1620mm reach');
end
