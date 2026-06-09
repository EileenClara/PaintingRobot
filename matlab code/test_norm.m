addpath(genpath('D:/Matlab/robotics-toolbox-matlab'));
rehash;
addpath(pwd);

% Simulate Link.m's defaults
opt.theta = [];
opt.a = 0;
opt.d = [];
opt.alpha = 0;
opt.G = 0;
opt.B = 0;
opt.Tc = [0 0];
opt.Jm = 0;
opt.I = zeros(3,3);
opt.m = 0;
opt.r = [0 0 0];
opt.offset = 0;
opt.qlim = [];
opt.type = {[], 'revolute', 'prismatic', 'fixed'};
opt.convention = {'standard', 'modified'};
opt.sym = false;
opt.flip = false;

fprintf('Before tb_optparse: size=%dx%d\n', size(opt,1), size(opt,2));
fprintf('  opt.type class=%s size=%dx%d\n', class(opt.type), size(opt.type,1), size(opt.type,2));

[opt2, args] = tb_optparse(opt, 'd', 0.5, 'a', 0.2, 'alpha', -pi/2);

fprintf('After tb_optparse: size=%dx%d\n', size(opt2,1), size(opt2,2));
fprintf('  opt2.type class=%s\n', class(opt2.type));
fprintf('  opt2.d=%g, opt2.a=%g, opt2.alpha=%g\n', opt2.d, opt2.a, opt2.alpha);
fprintf('  opt2.convention class=%s\n', class(opt2.convention));

% Now test the if
try
    if opt2.type
        fprintf('if opt2.type: entered block\n');
    else
        fprintf('if opt2.type: skipped block\n');
    end
catch ME
    fprintf('if opt2.type FAILED: %s\n', ME.message);
end
