function tbl = singularity_demo(ctx, cfg)
% SINGULARITY_DEMO  Task 7: singularities of the Epson C8 and a shoulder singularity pass.
%   tbl = singularity_demo(ctx, cfg)
%   Inputs:
%     ctx  struct from open_station
%     cfg  struct from project_config
%   Output:
%     tbl  table, one row per distance, feedback and solver: smallest |det(J)| and
%          manipulability w = sqrt(det(J*J')), largest condition number,
%          smallest rcond, peak |qd_i| / qd_max_i and its joint, time above
%          the datasheet speed limit (s), largest TCP position error (m),
%          closest wrist centre distance to the J1 axis (m) and the travel
%          of joint 1 (rad)
%   Analytic part: at the wrist centre the Jacobian is block lower
%   triangular, so det(J) = det(J11) * det(J22) with
%     det(J22) = -sin(q5)                                  (wrist)
%     det(J11) = a2 * rho(q2,q3) * (d4*cos(q3) + a3*sin(q3)) (shoulder, elbow)
%     rho = a1 + a2*sin(q2) + d4*cos(q2+q3) + a3*sin(q2+q3)
%   rho is the signed distance of the wrist centre from the J1 axis. The
%   determinant does not depend on the reference point (J_tcp = [I -[r]x; 0 I]
%   * J_wc), so det(jacobian_analytic) has the same factors. The identities
%   are checked symbolically and numerically.
%   Scenario: the wrist centre moves 0.4 m on a straight line that passes
%   the J1 axis at 50, 10 and 1 mm (shoulder singularity), with the flange
%   pointing up so that a base rotation is taken by q6 and q5 stays away
%   from 0. Each line (Ts = 1 ms, quintic, 4 s) is run once with qd = J \ x
%   and once with DLS (lambda = 0.02), both open loop as in the assignment
%   (K = 0) and with CLIK (K = 20 1/s) for comparison. The open-loop 1 mm
%   runs are played on the RoboDK robot.
%   Writes results/task7_singularities.txt, task7_summary.csv,
%   task7_d50mm.png, task7_d10mm.png, task7_d1mm.png (open loop, J \ x),
%   task7_dls.png (open loop) and task7_dls_clik.png (CLIK).
MDH = epson_c8_mdh();
a1 = MDH(2, 2);
a2 = MDH(3, 2);
a3 = MDH(4, 2);
d4 = MDH(4, 3);
d6 = MDH(6, 3);
rhoOf = @(q) a1 + a2 * sin(q(2)) + d4 * cos(q(2) + q(3)) + a3 * sin(q(2) + q(3));
detOf = @(q) -a2 * rhoOf(q) * (d4 * cos(q(3)) + a3 * sin(q(3))) * sin(q(5));

analytic = derive_det(MDH);
rng(14);
for k = 1:10
    q = (rand(6, 1) - 0.5) * 2 * pi;
    assert(abs(det(jacobian_analytic(q)) - detOf(q)) < 1e-12, 'det(jacobian_analytic) does not match the factored form.');
end

% Shoulder-singular configuration: q2 = 30 deg, q3 from rho = 0.
q2s = deg2rad(30);
q3s = fzero(@(x) rhoOf([0; q2s; x]), deg2rad(-167));
qs = [0; q2s; q3s; 0; deg2rad(30); 0];
frames = mdh_frames(qs, MDH);
assert(norm(frames(1:2, 4, 4)) < 1e-12, 'The wrist centre of the singular configuration is not on the J1 axis.');
h = frames(3, 4, 4);
lastwarn('');
Js = jacobian_analytic(qs);
Js \ [0.1; 0; 0; 0; 0; 0];
[warnMsg, warnId] = lastwarn();

distances = [0.05 0.01 0.001];
solvers = {'inverse', 'dls'};
feedbacks = {'open loop', 'CLIK'};
L = 0.4;
tf = 4;
Ts = 1e-3;
K = 20;
lambda = 0.02;
qdMax = cfg.c8.maxJointSpeed;
tcpOf = @(pw) [eye(3), pw + [0; 0; d6]; 0 0 0 1] * ctx.T_tool;

gains = [0 K];
rows = cell(numel(distances) * 4, 13);
runs = cell(numel(distances), 2, 2);
for i = 1:numel(distances)
    d = distances(i);
    T0 = tcpOf([-L / 2; d; h]);
    T1 = tcpOf([L / 2; d; h]);
    q0 = rdk_solve_ik(ctx.robot, T0, ctx.T_tool, deg2rad([85; 55; -168; 0; 22; 5]), ctx.jointSense);
    assert(~isempty(q0), 'robot.SolveIK found no start configuration for d = %g m.', d);
    for f = 1:2
        for s = 1:2
            res = traj_cart(q0, T1, tf, Ts, MDH, ctx.T_tool, ...
                struct('orientation', 'constant', 'K', gains(f), 'solver', solvers{s}, 'lambda', lambda));
            M = numel(res.t);
            res.det = zeros(1, M);
            res.w = zeros(1, M);
            res.cond = zeros(1, M);
            res.rcond = zeros(1, M);
            res.rho = zeros(1, M);
            for n = 1:M
                J = jacobian_analytic(res.q(:, n));
                res.det(n) = det(J);
                res.w(n) = sqrt(abs(det(J * J')));
                res.cond(n) = cond(J);
                res.rcond(n) = rcond(J);
                res.rho(n) = rhoOf(res.q(:, n));
            end
            res.ratio = abs(res.qd) ./ qdMax;
            [peak, joint] = max(max(res.ratio, [], 2));
            runs{i, s, f} = res;
            rows((i - 1) * 4 + (f - 1) * 2 + s, :) = {d, feedbacks{f}, solvers{s}, min(abs(res.det)), min(res.w), ...
                max(res.cond), min(res.rcond), peak, joint, Ts * nnz(any(res.ratio > 1, 1)), ...
                max(res.pos_err), min(abs(res.rho)), res.q(1, end) - res.q(1, 1)};
        end
    end
end
tbl = cell2table(rows, 'VariableNames', {'distance_m', 'feedback', 'solver', 'min_abs_det', 'min_manipulability', ...
    'max_cond', 'min_rcond', 'speed_ratio', 'peak_joint', 'time_over_limit_s', 'max_pos_err_m', ...
    'min_wrist_axis_distance_m', 'q1_travel_rad'});
writetable(tbl, fullfile(cfg.paths.results, 'task7_summary.csv'));
fprintf('\nTask 7: shoulder singularity pass (open loop and CLIK K = %g 1/s, Ts = %g s, DLS lambda = %g)\n', K, Ts, lambda);
disp(tbl);

for i = 1:numel(distances)
    plot_case(runs{i, 1, 1}, distances(i), fullfile(cfg.paths.results, sprintf('task7_d%gmm.png', distances(i) * 1000)));
end
plot_dls(runs(:, :, 1), distances, lambda, 'open loop', fullfile(cfg.paths.results, 'task7_dls.png'));
plot_dls(runs(:, :, 2), distances, lambda, sprintf('CLIK, K = %g 1/s', K), fullfile(cfg.paths.results, 'task7_dls_clik.png'));
write_summary(fullfile(cfg.paths.results, 'task7_singularities.txt'), analytic, MDH, qs, h, ...
    rcond(Js), warnId, warnMsg, tbl, cfg);

step = round(0.01 / Ts);
for s = 1:2
    Q = runs{end, s, 1}.q;
    rdk_play(ctx.robot, Q(:, unique([1:step:size(Q, 2), size(Q, 2)])), ctx.jointSense, 0.01);
end
end

function analytic = derive_det(MDH)
% DERIVE_DET  Symbolic factorisation of det(J) at the wrist centre.
%   Input: MDH 6 x 4 table (rad, m)
%   Output (struct of char): J12 (upper right block), det11, det22, rho,
%   elbow; stops with an error if an identity of the header fails.
q = sym('q', [6 1], 'real');
Jw = jacobian_geometric(q, sym(MDH), sym(pose_trans([0 0 -MDH(6, 3)])));
J12 = simplify(Jw(1:3, 4:6));
det11 = simplify(det(Jw(1:3, 1:3)));
det22 = simplify(det(Jw(4:6, 4:6)));
a1 = sym(MDH(2, 2));
a2 = sym(MDH(3, 2));
a3 = sym(MDH(4, 2));
d4 = sym(MDH(4, 3));
rho = a1 + a2 * sin(q(2)) + d4 * cos(q(2) + q(3)) + a3 * sin(q(2) + q(3));
elbow = d4 * cos(q(3)) + a3 * sin(q(3));
assert(isequal(J12, sym(zeros(3))), 'J12 at the wrist centre is not zero.');
assert(isequal(simplify(det11 - a2 * rho * elbow), sym(0)), 'det(J11) does not factor as a2*rho*elbow.');
assert(isequal(simplify(det22 + sin(q(5))), sym(0)), 'det(J22) is not -sin(q5).');
analytic = struct('J12', char(J12), 'det11', char(det11), 'det22', char(det22), 'rho', char(rho), 'elbow', char(elbow));
end

function plot_case(res, d, fileName)
% PLOT_CASE  det(J), manipulability, condition number and joint speeds of one run.
%   Inputs: res traj_cart struct extended with det, w, cond and ratio
%   (|qd_i| / qd_max_i); d closest wrist centre distance to the J1 axis (m);
%   fileName output image path (char)
fig = make_figure();
fig.Position(3:4) = [1300 800];
layout = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
t = res.t;

ax = nexttile(layout);
plot(ax, t, res.det, 'LineWidth', 1.2, 'DisplayName', 'det(J)');
grid(ax, 'on');
xlabel(ax, 't [s]');
ylabel(ax, 'det(J) [m^3]');
title(ax, 'Jacobian determinant');
legend(ax, 'Location', 'best');

ax = nexttile(layout);
semilogy(ax, t, res.w, 'LineWidth', 1.2, 'DisplayName', 'w = sqrt(det(J J^T))');
grid(ax, 'on');
xlabel(ax, 't [s]');
ylabel(ax, 'w [m^3]');
title(ax, 'Manipulability');
legend(ax, 'Location', 'best');

ax = nexttile(layout);
semilogy(ax, t, res.cond, 'LineWidth', 1.2, 'DisplayName', '\kappa(J) = \sigma_{max} / \sigma_{min}');
grid(ax, 'on');
xlabel(ax, 't [s]');
ylabel(ax, '\kappa(J) [-]');
title(ax, 'Condition number');
legend(ax, 'Location', 'best');

ax = nexttile(layout);
h = semilogy(ax, t, max(res.ratio, 1e-6), 'LineWidth', 1.2);
set(h, {'DisplayName'}, compose('joint %d', 1:6)');
hold(ax, 'on');
over = any(res.ratio > 1, 1);
peak = max(res.ratio, [], 1);
plot(ax, t(over), peak(over), 'r.', 'MarkerSize', 8, 'DisplayName', 'above the limit');
yline(ax, 1, 'r--', 'DisplayName', 'datasheet limit');
grid(ax, 'on');
xlabel(ax, 't [s]');
ylabel(ax, '|dq_i/dt| / dq_{i,max} [-]');
title(ax, 'Joint speeds relative to the datasheet limits');
legend(ax, 'Location', 'eastoutside');
title(layout, sprintf('Shoulder singularity pass at %g m, dq/dt = J^{-1} dx_d/dt (open loop)', d));
save_figure(fig, fileName);
end

function plot_dls(runs, distances, lambda, feedback, fileName)
% PLOT_DLS  Peak joint speed ratio and tracking error, J \ x against DLS.
%   Inputs: runs cell (distance x solver) of extended traj_cart structs;
%   distances (m); lambda DLS damping; feedback label for the title (char);
%   fileName output image path (char)
fig = make_figure();
fig.Position(3:4) = [1500 750];
layout = tiledlayout(fig, 2, numel(distances), 'TileSpacing', 'compact', 'Padding', 'compact');
labels = {'J^{-1} (solved with J \\ x)', sprintf('DLS, \\lambda = %g', lambda)};
for row = 1:2
    for i = 1:numel(distances)
        ax = nexttile(layout, (row - 1) * numel(distances) + i);
        for s = 1:2
            r = runs{i, s};
            if row == 1
                semilogy(ax, r.t, max(r.ratio, [], 1), 'LineWidth', 1.2, 'DisplayName', labels{s});
            else
                semilogy(ax, r.t, max(r.pos_err, 1e-9), 'LineWidth', 1.2, 'DisplayName', labels{s});
            end
            hold(ax, 'on');
        end
        if row == 1
            yline(ax, 1, 'r--', 'DisplayName', 'datasheet limit');
            ylabel(ax, 'max_i |dq_i/dt| / dq_{i,max} [-]');
            title(ax, sprintf('%g m from the J1 axis', distances(i)));
        else
            ylabel(ax, '|p_d - p| [m]');
        end
        grid(ax, 'on');
        xlabel(ax, 't [s]');
        legend(ax, 'Location', 'best');
    end
end
title(layout, sprintf('Damped least squares against the plain inverse (%s)', feedback));
save_figure(fig, fileName);
end

function write_summary(fileName, analytic, MDH, qs, h, rcondS, warnId, warnMsg, tbl, cfg)
% WRITE_SUMMARY  Singular configurations and the scenario results as text.
%   Inputs: fileName output path (char); analytic struct from derive_det;
%   MDH table; qs shoulder-singular configuration (rad); h its wrist centre
%   height (m); rcondS rcond of J at qs; warnId, warnMsg MATLAB warning of
%   J \ x at qs; tbl result table; cfg project configuration
q3Elbow = atan2(-MDH(4, 3), MDH(4, 2));
fid = fopen(fileName, 'w');
cleanup = onCleanup(@() fclose(fid));
fprintf(fid, 'Task 7 - singularities of the Epson C8 (MDH joint coordinates)\n\n');
fprintf(fid, 'Jacobian at the wrist centre (frame 6 moved back by d6): J = [J11 J12; J21 J22]\n');
fprintf(fid, '  J12 = %s, so det(J) = det(J11) * det(J22)\n', analytic.J12);
fprintf(fid, '  det(J11) = %s\n', analytic.det11);
fprintf(fid, '           = a2 * rho * elbow, verified with simplify\n');
fprintf(fid, '  rho      = %s  (signed wrist centre distance from the J1 axis, m)\n', analytic.rho);
fprintf(fid, '  elbow    = %s\n', analytic.elbow);
fprintf(fid, '  det(J22) = %s\n', analytic.det22);
fprintf(fid, '  det(J) at the TCP equals det(J) at the wrist centre; checked in 10 random configurations.\n\n');
fprintf(fid, 'Singular configurations:\n');
fprintf(fid, '  wrist:    q5 = 0 (J4 and J6 aligned); RoboDK J5 = 0\n');
fprintf(fid, '  elbow:    tan(q3) = -d4/a3, q3 = %.4f rad (MDH), RoboDK J3 = %.4f rad: arm fully stretched,\n', ...
    q3Elbow, cfg.c8.jointSense(3) * q3Elbow);
fprintf(fid, '            the other root %.4f rad is outside the joint range\n', q3Elbow + pi);
fprintf(fid, '  shoulder: rho = 0, wrist centre on the J1 axis; reachable above the base, e.g.\n');
fprintf(fid, '            q = %s rad (MDH), wrist centre height %.3f m\n\n', mat2str(qs', 4), h);
fprintf(fid, 'MATLAB at the exact shoulder singularity: rcond(J) = %.3g\n', rcondS);
if isempty(warnId)
    fprintf(fid, '  J \\ x gave no warning\n');
else
    fprintf(fid, '  J \\ x warning %s: %s\n', warnId, warnMsg);
end
fprintf(fid, 'Smallest rcond along the test paths: %.3g (MATLAB warns below eps = %.3g)\n\n', min(tbl.min_rcond), eps);
fprintf(fid, 'Test path results (see task7_summary.csv):\n');
for k = 1:height(tbl)
    fprintf(fid, '  %5g m %-9s %-8s peak speed %7.2f x limit (joint %d), %.3f s over the limit, max TCP error %.2e m, q1 travel %7.3f rad\n', ...
        tbl.distance_m(k), tbl.feedback{k}, tbl.solver{k}, tbl.speed_ratio(k), tbl.peak_joint(k), tbl.time_over_limit_s(k), ...
        tbl.max_pos_err_m(k), tbl.q1_travel_rad(k));
end
end
