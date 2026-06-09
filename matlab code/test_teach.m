addpath(genpath('D:/Matlab/robotics-toolbox-matlab'));
rehash;
addpath(pwd);

robot = irb5400_model();
fprintf('robot.plotopt length: %d\n', length(robot.plotopt));
disp(robot.plotopt);
fprintf('robot.plotopt class: %s\n', class(robot.plotopt));

% Try teach
q = [0 -0.5 0.5 0 0.8 0];
try
    robot.teach(q);
    fprintf('teach OK\n');
catch ME
    fprintf('FAIL: %s\n  at %s:%d\n', ME.message, ME.stack(1).name, ME.stack(1).line);
    for k = 2:min(5, length(ME.stack))
        fprintf('  at %s:%d\n', ME.stack(k).name, ME.stack(k).line);
    end
end
