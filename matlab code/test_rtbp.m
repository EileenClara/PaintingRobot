addpath(genpath('D:/Matlab/robotics-toolbox-matlab'));
rehash;
addpath(pwd);

% Simulate RTBPlot calling tb_optparse
% 默认值 (从 plot_options 抄出来)
opt.workspace = [];
opt.tilesize = [];
opt.lightpos = [];
opt.view = [];
opt.top = false;
opt.raise = [];
opt.shadow = false;
opt.ortho = false;
opt.fov = [];
opt.scale = 1;
opt.fps = 5;
opt.mag = 1.5;
opt.dims = [];
opt.pointparams = [];
opt.jointcolors = [];
opt.linkcolors = [];
opt.facesalpha = 1;
opt.xyz = [];
opt.moviefmt = {};
opt.traildelta = 0.1;
opt.trailwidth = 5;
opt.trailcolor = 'b';
opt.alpha = 1;
opt.zlim = [];
opt.eulermat = [];
opt.sphericalwrist = [];

% Simulate options from robot.plotopt
robot.plotopt = {'workspace', [-1.5 1.5 -0.5 2.5 0 2.5], ...
                 'tilesize',  1.5, ...
                 'lightpos',  [1 1 1]};
options = [robot.plotopt {}];   % 模拟 plot() 的 args
fprintf('options length: %d\n', length(options));
fprintf('options: '); disp(options);

try
    [opt2, args] = tb_optparse(opt, options);
    disp('OK');
catch ME
    fprintf('FAIL: %s\n  at tb_optparse:%d\n', ME.message, ME.stack(1).line);
end
