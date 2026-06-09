addpath(genpath('D:/Matlab/robotics-toolbox-matlab'));
rehash;
addpath(pwd, '-begin');

robot = irb5400_model();
[path, pipe, colorNames] = generate_paint_path();
qTraj = solve_ik(robot, path, [], false);
fprintf('qTraj size: %dx%d\n', size(qTraj,1), size(qTraj,2));
fprintf('qTraj row 1: '); disp(qTraj(1,:));
fprintf('qTraj row 60: '); disp(qTraj(60,:));

% 测 joint_positions
q = qTraj(60, :);
pos = joint_positions(robot, q) * 1000;
fprintf('joint_positions row 1 (mm): '); disp(pos(1,:));
fprintf('joint_positions row end (mm): '); disp(pos(end,:));

% 测 figure + getframe
fig = figure('Position', [200 200 800 600], 'Resize', 'off');
fprintf('fig handle valid: %d\n', isvalid(fig));
fprintf('fig class: %s\n', class(fig));
drawnow;
fr = getframe(fig);
fprintf('getframe fig: %dx%d\n', size(fr.cdata,1), size(fr.cdata,2));

close(fig);
fprintf('--- done ---\n');
