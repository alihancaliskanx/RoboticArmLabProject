function tbl = task5_joint_trajectory(ctx, cfg)
% TASK5_JOINT_TRAJECTORY  Task 5: cubic and quintic joint-space trajectories.
%   tbl = task5_joint_trajectory(ctx, cfg)
%   Inputs:
%     ctx  struct from open_station
%     cfg  struct from project_config
%   Output:
%     tbl  table, one row per trajectory (single segment and via point,
%          cubic and quintic): requested and chosen durations (s), peak
%          |qd_i| / qd_max_i before and after the choice, the joint that
%          sets the duration, the largest |qdd| (rad/s^2) and the largest
%          |qdd| at t = 0 (rad/s^2)
%   A requested duration that exceeds the datasheet joint speeds is
%   stretched by the peak speed ratio (the peak speed of a polynomial
%   segment scales with 1/T) and rounded up to a multiple of Ts. Cubic and
%   quintic share the stretched durations so that their accelerations can be
%   compared. The quintic trajectories are played on the RoboDK robot.
%   Writes results/task5_speed_check.csv, task5_single_segment.png,
%   task5_via_point.png, task5_tcp_path.png and task5_summary.txt.
Ts = 0.01;
qdMax = cfg.c8.maxJointSpeed;
% Start, via and end point as read on the RoboDK joint panel, deg.
pointsDeg = [-60 -20 30 -45 -50 -90;
              10 -45 60  30 -70  45;
              80   5 20  90 -30 200];
P = zeros(6, 3);
for k = 1:3
    P(:, k) = joints_rdk2mdh(pointsDeg(k, :), ctx.jointSense);
end

name = {'single'; 'single'; 'via'; 'via'};
order = [3; 5; 3; 5];
points = {P(:, [1 3]); P(:, [1 3]); P; P};
tReq = {0.5; 0.5; [0.4 0.4]; [0.4 0.4]};
ratioReq = zeros(4, 1);
for c = 1:4
    [~, ~, qd] = traj_joint(points{c}, tReq{c}, order(c), Ts);
    ratioReq(c) = max(max(abs(qd), [], 2) ./ qdMax);
end

tSeg = cell(4, 1);
traj = struct('t', {}, 'q', {}, 'qd', {}, 'qdd', {});
ratio = zeros(4, 1);
joint = zeros(4, 1);
for c = 1:4
    factor = max([ratioReq(strcmp(name, name{c})); 1]);
    tSeg{c} = ceil(tReq{c} * factor / Ts - 1e-9) * Ts;
    [traj(c).t, traj(c).q, traj(c).qd, traj(c).qdd] = traj_joint(points{c}, tSeg{c}, order(c), Ts);
    [ratio(c), joint(c)] = max(max(abs(traj(c).qd), [], 2) ./ qdMax);
    inLimits = traj(c).q >= cfg.c8.jointLimitsMdh(:, 1) & traj(c).q <= cfg.c8.jointLimitsMdh(:, 2);
    assert(all(inLimits, 'all'), 'Task 5 trajectory %d leaves the joint range.', c);
end
assert(all(ratio <= 1 + 1e-12), 'Task 5 joint speeds exceed the datasheet limits.');

tbl = table(name, order, cellfun(@sum, tReq), ratioReq, cellfun(@sum, tSeg), ratio, joint, ...
    arrayfun(@(s) max(abs(s.qdd), [], 'all'), traj)', arrayfun(@(s) max(abs(s.qdd(:, 1))), traj)', ...
    'VariableNames', {'trajectory', 'order', 'duration_requested_s', 'speed_ratio_requested', ...
    'duration_s', 'speed_ratio', 'limiting_joint', 'max_qdd_rad_s2', 'max_qdd_at_start_rad_s2'});
writetable(tbl, fullfile(cfg.paths.results, 'task5_speed_check.csv'));
fprintf('\nTask 5: joint-space trajectories, peak |qd_i| / qd_max_i (datasheet)\n');
disp(tbl);

labels = {'cubic', 'quintic'};
plot_joint_trajectories(traj(1:2), labels, qdMax, [], ...
    'Single segment, rest to rest', fullfile(cfg.paths.results, 'task5_single_segment.png'));
plot_joint_trajectories(traj(3:4), labels, qdMax, tSeg{3}(1), ...
    'Two segments through a via point', fullfile(cfg.paths.results, 'task5_via_point.png'));
deviation = plot_tcp_paths(traj([2 3 4]), {'single segment (cubic and quintic)', 'via point, cubic', 'via point, quintic'}, ...
    P, ctx.T_tool, fullfile(cfg.paths.results, 'task5_tcp_path.png'));

write_summary(fullfile(cfg.paths.results, 'task5_summary.txt'), tSeg, deviation);

rdk_play(ctx.robot, traj(2).q, ctx.jointSense, Ts);
rdk_play(ctx.robot, traj(4).q, ctx.jointSense, Ts);
end

function plot_joint_trajectories(traj, labels, qdMax, tVia, titleText, fileName)
% PLOT_JOINT_TRAJECTORIES  q, qd and qdd of every joint for several trajectories.
%   Inputs:
%     traj       struct array with fields t (1 x M, s), q (rad), qd (rad/s),
%                qdd (rad/s^2), each 6 x M
%     labels     legend entry per trajectory (cellstr)
%     qdMax      datasheet joint speed limits, 6x1, rad/s
%     tVia       times of the via points, s (empty for none)
%     titleText  figure title (char)
%     fileName   output image path (char)
fig = make_figure();
fig.Position(3:4) = [1800 820];
layout = tiledlayout(fig, 3, 6, 'TileSpacing', 'compact', 'Padding', 'compact');
fields = {'q', 'qd', 'qdd'};
units = {'q_%d [rad]', 'dq_%d/dt [rad/s]', 'd^2q_%d/dt^2 [rad/s^2]'};
for r = 1:3
    for j = 1:6
        ax = nexttile(layout);
        hold(ax, 'on');
        for k = 1:numel(traj)
            plot(ax, traj(k).t, traj(k).(fields{r})(j, :), 'LineWidth', 1.2, 'DisplayName', labels{k});
        end
        if r == 2
            h = yline(ax, [-qdMax(j) qdMax(j)], 'r--', 'DisplayName', 'datasheet speed limit');
            h(2).HandleVisibility = 'off';
        end
        if ~isempty(tVia)
            xline(ax, tVia, 'k:', 'DisplayName', 'via point');
        end
        grid(ax, 'on');
        xlabel(ax, 't [s]');
        ylabel(ax, sprintf(units{r}, j));
        if r == 1
            title(ax, sprintf('Joint %d', j));
        end
        if r == 2 && j == 1
            lgd = legend(ax);
        end
    end
end
lgd.Layout.Tile = 'south';
lgd.Orientation = 'horizontal';
title(layout, titleText);
save_figure(fig, fileName);
end

function deviation = plot_tcp_paths(traj, labels, P, T_tool, fileName)
% PLOT_TCP_PATHS  3D TCP paths of joint-space trajectories and the straight chord.
%   Inputs:
%     traj      struct array with field q (6 x M, rad)
%     labels    legend entry per trajectory (cellstr)
%     P         6 x 3 start, via and end joints, rad
%     T_tool    flange to TCP transform, 4x4, m
%     fileName  output image path (char)
%   Output:
%     deviation  largest distance of each TCP path from the straight line
%                between its start and end point, m (1 x numel(traj))
MDH = epson_c8_mdh();
fig = make_figure();
ax = axes(fig);
hold(ax, 'on');
deviation = zeros(1, numel(traj));
for k = 1:numel(traj)
    p = zeros(3, size(traj(k).q, 2));
    for i = 1:size(p, 2)
        T = fk_mdh(traj(k).q(:, i), MDH, T_tool);
        p(:, i) = T(1:3, 4);
    end
    u = (p(:, end) - p(:, 1)) / norm(p(:, end) - p(:, 1));
    deviation(k) = max(vecnorm(cross(p - p(:, 1), repmat(u, 1, size(p, 2)))));
    plot3(ax, p(1, :), p(2, :), p(3, :), 'LineWidth', 1.5, 'DisplayName', labels{k});
end
c = zeros(3, 3);
for k = 1:3
    T = fk_mdh(P(:, k), MDH, T_tool);
    c(:, k) = T(1:3, 4);
end
plot3(ax, c(1, [1 3]), c(2, [1 3]), c(3, [1 3]), 'k--', 'DisplayName', 'straight line start-end');
plot3(ax, c(1, :), c(2, :), c(3, :), 'ko', 'MarkerFaceColor', 'k', 'DisplayName', 'start, via, end');
grid(ax, 'on');
axis(ax, 'equal');
view(ax, 3);
xlabel(ax, 'x [m]');
ylabel(ax, 'y [m]');
zlabel(ax, 'z [m]');
title(ax, 'TCP path of the joint-space trajectories (robot base frame)');
legend(ax, 'Location', 'northeastoutside');
save_figure(fig, fileName);
end

function write_summary(fileName, tSeg, deviation)
% WRITE_SUMMARY  Boundary conditions and results of Task 5 as text.
%   Inputs:
%     fileName   output text path (char)
%     tSeg       chosen segment durations per trajectory (cell, s)
%     deviation  largest TCP distance from the straight chord, m (1 x 3)
fid = fopen(fileName, 'w');
cleanup = onCleanup(@() fclose(fid));
fprintf(fid, 'Task 5 - joint-space trajectories\n\n');
fprintf(fid, 'Boundary conditions of a segment from q_a to q_b in time T:\n');
fprintf(fid, '  cubic:   q(0) = q_a, q(T) = q_b, qd(0) = v_a, qd(T) = v_b\n');
fprintf(fid, '  quintic: as cubic and qdd(0) = qdd(T) = 0\n');
fprintf(fid, '  v = 0 at the start and end; at a via point v = mean of the adjacent\n');
fprintf(fid, '  segment slopes if they have the same sign, otherwise 0.\n');
fprintf(fid, 'Rest to rest (v_a = v_b = 0), dq = q_b - q_a:\n');
fprintf(fid, '  cubic:   q = q_a + dq*(3*tau^2 - 2*tau^3), tau = t/T; peak qd = 1.5*dq/T,\n');
fprintf(fid, '           qdd(0) = 6*dq/T^2 (jumps from rest, infinite jerk)\n');
fprintf(fid, '  quintic: q = q_a + dq*(10*tau^3 - 15*tau^4 + 6*tau^5); peak qd = 1.875*dq/T,\n');
fprintf(fid, '           qdd(0) = 0, peak qdd = 5.77*dq/T^2 at tau = 0.21\n\n');
fprintf(fid, 'Chosen durations (s): single segment %.2f, via point %.2f + %.2f\n', ...
    tSeg{1}, tSeg{3}(1), tSeg{3}(2));
fprintf(fid, 'Largest TCP distance from the straight start-end line: single %.1f mm, via cubic %.1f mm, via quintic %.1f mm\n', ...
    deviation * 1000);
fprintf(fid, 'The trajectories are planned in joint space (a single segment moves along a straight\n');
fprintf(fid, 'line in q); the TCP position is the nonlinear function fk_mdh(q), so the TCP path is curved.\n');
end
