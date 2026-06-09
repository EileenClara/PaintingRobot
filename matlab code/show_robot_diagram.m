function show_robot_diagram()
    addpath(pwd);
    setup_rtb;

    robot = irb5400_model();
    robot.plotopt = {'workspace', [-1.5 1.5 -2 2 0 2.5], ...
                     'tilesize',  1.5, ...
                     'lightpos',  [1 1 1], ...
                     'name', 0};

    % % 4 个姿态 (rad)
    % q_zero   = [0 0 0 0 0 0];                          % 零位: 大臂沿 +X 伸
    % q_fold   = [0 -pi/2 pi/2 0 0 0];                   % 折起
     q_stretch = [0 -0.4 1.2 0 0 0];                    % 水平伸展
    % q_paint  = [pi/3 -0.6 1.4 0 pi/2 0];               % 模拟喷涂工作位

    % labels = {'零位 (q=0)', '折起 (J2=-90°)', '水平伸展', '喷涂工作位'};
    % qs     = {q_zero, q_fold, q_stretch, q_paint};

    % % ============================================================
    % % 图 1: 4 个典型姿态
    % % ============================================================
    % fig1 = figure('Name', 'IRB5400 4 姿态', 'Color', 'w', 'Position', [50 100 1600 450]);
    % for k = 1:4
    %     ax = subplot(1, 4, k);
    %     plot_robot_in_axes(robot, qs{k});
    %     view(ax, 35, 25);
    %     xlabel(ax, 'X (m)'); ylabel(ax, 'Y (m)'); zlabel(ax, 'Z (m)');
    %     grid(ax, 'on');
    %     add_base_marker(ax);
    %     title(sprintf('(%c) %s', 'a'+k-1, labels{k}), 'FontWeight', 'bold');
    % end
    % sgtitle('IRB5400 喷涂机器人 — 4 个典型姿态 (基座在原点 (0,0,0))', ...
    %         'FontSize', 13, 'FontWeight', 'bold');
    % exportgraphics(fig1, 'image/irb5400_4poses.png', 'Resolution', 120);

    % ============================================================
    % 图 2: 俯视 + 侧视 (伸展姿态)
    % ============================================================
    fig2 = figure('Name', 'IRB5400 俯视/侧视', 'Color', 'w', 'Position', [50 600 1100 480]);
    ax = subplot(1, 2, 1);
    plot_robot_in_axes(robot, q_stretch);
    view(ax, 0, 90);    % 俯视
    xlabel(ax, 'X (m)'); ylabel(ax, 'Y (m)'); grid(ax, 'on');
    add_base_marker(ax);
    title('(e) 俯视 (XY 平面) — 看 J1 旋转方向', 'FontWeight', 'bold');

    ax = subplot(1, 2, 2);
    plot_robot_in_axes(robot, q_stretch);
    view(ax, 90, 0);    % 侧视
    xlabel(ax, 'Y (m)'); zlabel(ax, 'Z (m)'); grid(ax, 'on');
    add_base_marker(ax);
    title('(f) 侧视 (YZ 平面) — 看 J2/J3 升降', 'FontWeight', 'bold');
    sgtitle('IRB5400 水平伸展姿态 — 俯视 + 侧视', 'FontSize', 13, 'FontWeight', 'bold');
    exportgraphics(fig2, 'image/irb5400_views.png', 'Resolution', 120);

    % ============================================================
    % 图 3: 关节标注 + DH 参数 + 基座坐标
    % ============================================================
    fig3 = figure('Name', 'IRB5400 关节标注', 'Color', 'w', 'Position', [1200 100 800 750]);
    plot_robot_in_axes(robot, q_stretch);
    view(35, 25);
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)'); grid on;
    add_base_marker(gca);
    title('IRB5400 关节定义 (DH 示意)', 'FontWeight', 'bold');

    % 在每个 link 末端加文字标签
    hold on;
    pos = joint_positions(robot, q_stretch);   % m, (7 x 3)
    labels2 = {'Base', 'J1', 'J2', 'J3', 'J4', 'J5', 'J6 (末端)'};
    for k = 1:size(pos, 1)
        text(pos(k,1), pos(k,2), pos(k,3)+0.1, sprintf('  %s', labels2{k}), ...
             'FontSize', 10, 'FontWeight', 'bold', 'Color', [0.1 0.2 0.5]);
    end
    % DH 参数 (放右上角)
    text(0.6, 2.3, 0.5, ...
         {'DH 参数 (m, rad):', ...
          'J1: d=0.5, a=0.2, α=-π/2', ...
          'J2: a=0.8, α=0', ...
          'J3: a=1.0, α=0', ...
          'J4: d=1.2, a=0.15, α=-π/2', ...
          'J5: α=π/2', ...
          'J6: d=0.15'}, ...
         'FontSize', 8, 'BackgroundColor', 'w', 'EdgeColor', 'k');
    exportgraphics(fig3, 'image/irb5400_diagram.png', 'Resolution', 120);

    fprintf('  ✓ IRB5400 示意图已保存 (基座在 (0,0,0)):\n');
    fprintf('    - image/irb5400_views.png     (俯视 + 侧视)\n');
    fprintf('    - image/irb5400_diagram.png   (关节标注 + DH 参数)\n');
end


function plot_robot_in_axes(robot, q)
% 辅助: 在当前 axes 里画 robot.plot, 强制 axis equal, 设工作空间
    ax = gca;
    robot.plot(q);
    axis(ax, 'equal');
    xlim(ax, [-1.5 3]);
    ylim(ax, [-2 2]);
    zlim(ax, [-2.5 2.5]);
    view(ax, 35, 25);
    hold(ax, 'on');
end


function add_base_marker(ax)
% 辅助: 在 (0, 0, 0) 加一个黑色十字标记 + "Base (0,0,0)" 标签
    hold(ax, 'on');
    s = 0.15;
    plot3(ax, [-s s], [0 0], [0 0], 'k-', 'LineWidth', 2);
    plot3(ax, [0 0], [-s s], [0 0], 'k-', 'LineWidth', 2);
    plot3(ax, 0, 0, 0, 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'k');
    text(ax, 0.05, 0.3, 0.05, 'Base (0, 0, 0)', ...
         'FontSize', 8, 'FontWeight', 'bold', 'Color', 'k', ...
         'BackgroundColor', [1 1 0.8], 'EdgeColor', 'k');
end