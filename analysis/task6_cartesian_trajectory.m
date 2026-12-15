function tbl = task6_cartesian_trajectory(ctx, cfg)
% TASK6_CARTESIAN_TRAJECTORY  Task 6: straight painting stroke in Cartesian space.
%   tbl = task6_cartesian_trajectory(ctx, cfg)
%   Inputs:
%     ctx  struct from open_station
%     cfg  struct from project_config
%   Output:
%     tbl  table, one row per method (open-loop resolved rate, CLIK,
%          robot.SolveIK at every sample): maximum and final TCP position
%          error (mm), maximum orientation error (deg), largest joint
%          difference from the SolveIK solution (deg) and peak
%          |qd_i| / qd_max_i
%   The stroke moves the paint gun TCP 0.4 m along the base x axis, 0.45 m
%   in front of and 0.1 m above the robot base, in 2 s (quintic s(t)). The
%   spray points down and turns by 20 deg about the vertical axis on the way
%   (axis-angle interpolation). The start joints come from robot.SolveIK
%   near a hand-picked configuration. The open-loop error is computed for several
%   sampling times; the largest Ts with an open-loop error below 1 mm is
%   used for the comparison. The CLIK result is played on the RoboDK robot.
%   Writes results/task6_ts_study.csv, task6_methods.csv, task6_ts_study.png,
%   task6_errors.png and task6_path_3d.png.
MDH = epson_c8_mdh();
tf = 2;
K = 20;
tolOpen = 1e-3;
TsList = [0.05 0.02 0.01 0.005 0.002 0.001];

T0 = pose_trans([-0.2 0.45 0.1]) * pose_roty(pi);
T_goal = pose_trans([0.2 0.45 0.1]) * pose_rotz(deg2rad(20)) * pose_roty(pi);
q0 = rdk_solve_ik(ctx.robot, T0, ctx.T_tool, joints_rdk2mdh([43 -47 24 21 -89 42], ctx.jointSense), ctx.jointSense);
assert(~isempty(q0), 'robot.SolveIK found no start configuration for the stroke.');

maxErr = zeros(numel(TsList), 2);
for k = 1:numel(TsList)
    open = traj_cart(q0, T_goal, tf, TsList(k), MDH, ctx.T_tool, struct('K', 0));
    clik = traj_cart(q0, T_goal, tf, TsList(k), MDH, ctx.T_tool, struct('K', K));
    maxErr(k, :) = [max(open.pos_err), max(clik.pos_err)];
    if k == 1
        openCoarse = open;
    end
end
Ts = max(TsList(maxErr(:, 1) < tolOpen));
assert(~isempty(Ts), 'No sampling time in TsList keeps the open-loop error below %g mm.', tolOpen * 1000);
writetable(table(TsList', maxErr(:, 1) * 1000, maxErr(:, 2) * 1000, ...
    'VariableNames', {'Ts_s', 'open_loop_max_pos_err_mm', 'clik_max_pos_err_mm'}), ...
    fullfile(cfg.paths.results, 'task6_ts_study.csv'));

open = traj_cart(q0, T_goal, tf, Ts, MDH, ctx.T_tool, struct('K', 0));
clik = traj_cart(q0, T_goal, tf, Ts, MDH, ctx.T_tool, struct('K', K));

M = numel(clik.t);
qIk = zeros(6, M);
ikPos = zeros(1, M);
ikAng = zeros(1, M);
qPrev = q0;
for i = 1:M
    q = rdk_solve_ik(ctx.robot, clik.T_d(:, :, i), ctx.T_tool, qPrev, ctx.jointSense);
    assert(~isempty(q), 'robot.SolveIK found no solution at t = %.3f s.', clik.t(i));
    [ikPos(i), ikAng(i)] = pose_error(fk_mdh(q, MDH, ctx.T_tool), clik.T_d(:, :, i));
    qIk(:, i) = q;
    qPrev = q;
end
qdIk = gradient(qIk, Ts);

qdMax = cfg.c8.maxJointSpeed;
method = {'open loop'; 'CLIK'; 'SolveIK'};
posErr = {open.pos_err; clik.pos_err; ikPos};
angErr = {open.ang_err; clik.ang_err; ikAng};
qAll = {open.q; clik.q; qIk};
qdAll = {open.qd; clik.qd; qdIk};
tbl = table(method, repmat(Ts, 3, 1), [0; K; NaN], ...
    cellfun(@(e) max(e) * 1000, posErr), cellfun(@(e) e(end) * 1000, posErr), cellfun(@(e) rad2deg(max(e)), angErr), ...
    cellfun(@(q) rad2deg(max(abs(q - qIk), [], 'all')), qAll), cellfun(@(qd) max(max(abs(qd), [], 2) ./ qdMax), qdAll), ...
    'VariableNames', {'method', 'Ts_s', 'K_per_s', 'max_pos_err_mm', 'final_pos_err_mm', 'max_ang_err_deg', ...
    'max_joint_diff_to_solveik_deg', 'speed_ratio'});
writetable(tbl, fullfile(cfg.paths.results, 'task6_methods.csv'));
fprintf('\nTask 6: Cartesian stroke, Ts = %g s (largest Ts with open-loop error < %g mm)\n', Ts, tolOpen * 1000);
fprintf('%8s %24s %20s\n', 'Ts [s]', 'open-loop max err [mm]', 'CLIK max err [mm]');
fprintf('%8g %24.4f %20.4f\n', [TsList', maxErr * 1000]');
disp(tbl);
assert(max(clik.pos_err) < max(open.pos_err), 'CLIK does not reduce the open-loop error.');
assert(max(ikPos) < 1e-6, 'robot.SolveIK solutions do not reach the desired poses.');

plot_ts_study(TsList, maxErr, tolOpen, Ts, K, fullfile(cfg.paths.results, 'task6_ts_study.png'));
plot_errors(open, clik, ikPos, ikAng, qIk, K, fullfile(cfg.paths.results, 'task6_errors.png'));
plot_path(clik, {openCoarse, open, clik}, ...
    {sprintf('open loop, Ts = %g s', TsList(1)), sprintf('open loop, Ts = %g s', Ts), sprintf('CLIK, K = %g 1/s, Ts = %g s', K, Ts)}, ...
    fullfile(cfg.paths.results, 'task6_path_3d.png'));

step = max(1, round(0.01 / Ts));
rdk_play(ctx.robot, clik.q(:, unique([1:step:M, M])), ctx.jointSense, 0.01);
end

function plot_ts_study(TsList, maxErr, tolOpen, Ts, K, fileName)
% PLOT_TS_STUDY  Maximum TCP position error against the sampling time.
%   Inputs: TsList (s), maxErr numel(TsList) x 2 [open loop, CLIK] (m),
%   tolOpen open-loop error bound (m), Ts chosen sampling time (s),
%   K CLIK gain (1/s), fileName output image path (char)
fig = make_figure();
ax = axes(fig);
loglog(ax, TsList, maxErr(:, 1) * 1000, 'o-', TsList, maxErr(:, 2) * 1000, 's-', 'LineWidth', 1.2);
hold(ax, 'on');
yline(ax, tolOpen * 1000, 'r--');
xline(ax, Ts, 'k:');
grid(ax, 'on');
xlabel(ax, 'T_s [s]');
ylabel(ax, 'max TCP position error [mm]');
title(ax, 'Euler integration: error against sampling time');
legend(ax, 'open loop (K = 0)', sprintf('CLIK (K = %g 1/s)', K), 'open-loop bound', sprintf('chosen T_s = %g s', Ts), ...
    'Location', 'southeast');
save_figure(fig, fileName);
end

function plot_errors(open, clik, ikPos, ikAng, qIk, K, fileName)
% PLOT_ERRORS  Tracking errors of the three methods and joint difference to SolveIK.
%   Inputs: open, clik structs from traj_cart; ikPos (m) and ikAng (rad)
%   errors of the SolveIK solutions; qIk 6 x M SolveIK joints (rad);
%   K CLIK gain (1/s); fileName output image path (char)
fig = make_figure();
fig.Position(3:4) = [1500 450];
layout = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
t = clik.t;
labels = {'open loop', sprintf('CLIK, K = %g 1/s', K), 'robot.SolveIK'};

ax = nexttile(layout);
semilogy(ax, t, open.pos_err * 1000, t, clik.pos_err * 1000, t, ikPos * 1000, 'LineWidth', 1.2);
grid(ax, 'on');
xlabel(ax, 't [s]');
ylabel(ax, '|p_d - p| [mm]');
title(ax, 'TCP position error');
legend(ax, labels, 'Location', 'best');

ax = nexttile(layout);
semilogy(ax, t, rad2deg(open.ang_err), t, rad2deg(clik.ang_err), t, rad2deg(ikAng), 'LineWidth', 1.2);
grid(ax, 'on');
xlabel(ax, 't [s]');
ylabel(ax, 'angle of R_d R^T [deg]');
title(ax, 'TCP orientation error');
legend(ax, labels, 'Location', 'best');

ax = nexttile(layout);
plot(ax, t, rad2deg(clik.q - qIk), 'LineWidth', 1.2);
grid(ax, 'on');
xlabel(ax, 't [s]');
ylabel(ax, 'q_{CLIK} - q_{SolveIK} [deg]');
title(ax, 'Joint difference, CLIK vs SolveIK');
legend(ax, compose('joint %d', 1:6), 'Location', 'best');
save_figure(fig, fileName);
end

function plot_path(ref, runs, labels, fileName)
% PLOT_PATH  Desired straight TCP path and the paths that were followed.
%   Inputs: ref struct from traj_cart (desired poses T_d); runs cell of
%   traj_cart structs; labels legend entry per run (cellstr); fileName
%   output image path (char)
%   The axes are not equally scaled, so that millimetre deviations stay
%   visible along the 0.4 m stroke.
fig = make_figure();
ax = axes(fig);
hold(ax, 'on');
p_d = squeeze(ref.T_d(1:3, 4, :));
plot3(ax, p_d(1, :), p_d(2, :), p_d(3, :), 'k-', 'LineWidth', 3, 'DisplayName', 'desired path');
for k = 1:numel(runs)
    plot3(ax, runs{k}.p(1, :), runs{k}.p(2, :), runs{k}.p(3, :), 'LineWidth', 1.5, 'DisplayName', labels{k});
end
grid(ax, 'on');
view(ax, 3);
xlabel(ax, 'x [m]');
ylabel(ax, 'y [m]');
zlabel(ax, 'z [m]');
title(ax, 'Straight painting stroke: desired and followed TCP path');
legend(ax, 'Location', 'northeastoutside');
save_figure(fig, fileName);
end
