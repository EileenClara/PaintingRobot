addpath(genpath('D:/Matlab/robotics-toolbox-matlab'));
rehash;
addpath(pwd);

% Simulate how Link.m calls tb_optparse
opt.theta = [];
opt.a = 0;
opt.d = [];
opt.alpha = 0;
opt.type = {[], 'revolute', 'prismatic', 'fixed'};
opt.convention = {'standard', 'modified'};

% Link.m does: tb_optparse(opt, varargin) where varargin is a cell
myVarargin = {'d', 0.5, 'a', 0.2, 'alpha', -pi/2};
fprintf('myVarargin length: %d, class: %s\n', length(myVarargin), class(myVarargin));

[opt2, args] = tb_optparse(opt, myVarargin);
fprintf('opt2.d=%g, opt2.a=%g, opt2.alpha=%g, opt2.type class=%s\n', ...
        opt2.d, opt2.a, opt2.alpha, class(opt2.type));
