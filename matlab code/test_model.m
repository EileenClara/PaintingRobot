addpath(genpath('D:/Matlab/robotics-toolbox-matlab'));
rehash;
addpath(pwd);

try
    L = Link('d', 0.500, 'a', 0.200, 'alpha', -pi/2);
    disp('L(1) OK');
    L(2) = Link('d', 0, 'a', 0.800, 'alpha', 0);
    disp('L(2) OK');
    L(3) = Link('d', 0, 'a', 1.000, 'alpha', 0);
    disp('L(3) OK');
    L(4) = Link('d', 1.200, 'a', 0.150, 'alpha', -pi/2);
    disp('L(4) OK');
    L(5) = Link('d', 0, 'a', 0, 'alpha', pi/2);
    disp('L(5) OK');
    L(6) = Link('d', 0.150, 'a', 0, 'alpha', 0);
    disp('L(6) OK');
    robot = SerialLink(L, 'name', 'IRB5400', 'manufacturer', 'ABB');
    disp('SerialLink OK');
catch ME
    fprintf('FAIL: %s\n  at %s:%d\n', ME.message, ME.stack(1).name, ME.stack(1).line);
    for k = 2:min(4, length(ME.stack))
        fprintf('  at %s:%d\n', ME.stack(k).name, ME.stack(k).line);
    end
end
