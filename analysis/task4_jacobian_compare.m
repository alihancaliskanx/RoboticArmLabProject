function tbl = task4_jacobian_compare(ctx, cfg)
% TASK4_JACOBIAN_COMPARE  Task 4: analytic vs RoboDK-frame vs finite-difference Jacobians.
%   tbl = task4_jacobian_compare(ctx, cfg)
%   Inputs:
%     ctx  struct from open_station
%     cfg  struct from project_config
%   Output:
%     tbl  table, one row per random configuration: MDH joints (rad) and the
%          Frobenius norms ||J_analytic - J_robodk|| and ||J_analytic - J_fd||,
%          split into the linear part (m/rad) and the angular part (rad/rad).
%          J_fd is given for forward differences (delta = 1e-8 rad) and
%          central differences (delta = 1e-5 rad), the steps with the
%          smallest error in the delta study.
%   Writes results/task4_jacobian_compare.csv and results/task4_delta_effect.png.
%   Stops with an error if the RoboDK-frame Jacobian differs by more than 1e-9.
MDH = epson_c8_mdh();
lim = cfg.c8.jointLimits;
nConfig = 10;
deltaForward = 1e-8;
deltaCentral = 1e-5;
rng(4);
Q = ctx.jointSense .* (lim(:, 1) + rand(6, nConfig) .* (lim(:, 2) - lim(:, 1)));

err = zeros(nConfig, 6);
for k = 1:nConfig
    q = Q(:, k);
    Ja = jacobian_analytic(q);
    dR = Ja - jacobian_numeric_robodk(ctx.robot, q, ctx.jointSense);
    dF = Ja - jacobian_numeric_fd(q, MDH, ctx.T_tool, deltaForward, 'forward');
    dC = Ja - jacobian_numeric_fd(q, MDH, ctx.T_tool, deltaCentral, 'central');
    err(k, :) = [norm(dR(1:3, :), 'fro'), norm(dR(4:6, :), 'fro'), ...
        norm(dF(1:3, :), 'fro'), norm(dF(4:6, :), 'fro'), norm(dC(1:3, :), 'fro'), norm(dC(4:6, :), 'fro')];
end
tbl = table((1:nConfig)', Q', err(:, 1), err(:, 2), err(:, 3), err(:, 4), err(:, 5), err(:, 6), ...
    'VariableNames', {'config', 'q_mdh_rad', 'robodk_linear_m_per_rad', 'robodk_angular_rad_per_rad', ...
    'fd_forward_1e8_linear_m_per_rad', 'fd_forward_1e8_angular_rad_per_rad', ...
    'fd_central_1e5_linear_m_per_rad', 'fd_central_1e5_angular_rad_per_rad'});
writetable(tbl, fullfile(cfg.paths.results, 'task4_jacobian_compare.csv'));

fprintf('\nTask 4: ||J_analytic - J_numeric||_F in %d random configurations\n', nConfig);
fprintf('FD steps: forward %.0e rad, central %.0e rad\n', deltaForward, deltaCentral);
fprintf('%6s %12s %12s %12s %12s %12s %12s\n', 'config', 'RoboDK v', 'RoboDK w', 'fwd v', 'fwd w', 'cen v', 'cen w');
fprintf('%6d %12.3e %12.3e %12.3e %12.3e %12.3e %12.3e\n', [(1:nConfig)', err]');
assert(max(err(:, 1:2), [], 'all') < 1e-9, 'RoboDK-frame Jacobian differs from jacobian_analytic.');

delta_study(Q, MDH, ctx.T_tool, fullfile(cfg.paths.results, 'task4_delta_effect.png'));
end

function delta_study(Q, MDH, T_tool, fileName)
% DELTA_STUDY  Finite-difference Jacobian error as a function of the step size.
%   Inputs:
%     Q         6 x K MDH joint configurations, rad
%     MDH       6 x 4 MDH table (rad, m)
%     T_tool    flange to TCP transform, 4x4, m
%     fileName  output image path (char)
%   Plots the mean ||J_analytic - J_fd||_F over the K configurations for
%   delta = 1e-12 ... 1e-1 rad, forward and central differences, linear part
%   (m/rad) and angular part (rad/rad) separately, and prints the best step.
deltas = logspace(-12, -1, 45);
schemes = {'forward', 'central'};
meanErr = zeros(numel(deltas), 2, 2);
for s = 1:2
    for d = 1:numel(deltas)
        e = zeros(size(Q, 2), 2);
        for k = 1:size(Q, 2)
            D = jacobian_analytic(Q(:, k)) - jacobian_numeric_fd(Q(:, k), MDH, T_tool, deltas(d), schemes{s});
            e(k, :) = [norm(D(1:3, :), 'fro'), norm(D(4:6, :), 'fro')];
        end
        meanErr(d, s, :) = mean(e, 1);
    end
end

fig = make_figure();
parts = {'linear part, m/rad', 'angular part, rad/rad'};
for p = 1:2
    subplot(1, 2, p);
    loglog(deltas, meanErr(:, 1, p), 'o-', deltas, meanErr(:, 2, p), 's-');
    hold on;
    for s = 1:2
        [best, idx] = min(meanErr(:, s, p));
        loglog(deltas(idx), best, 'kp', 'MarkerSize', 12, 'HandleVisibility', 'off');
        fprintf('%s difference, %s: smallest mean error %.2e at delta = %.1e rad\n', schemes{s}, parts{p}, best, deltas(idx));
    end
    grid on;
    xlabel('\delta [rad]');
    ylabel(['mean ||J_{analytic} - J_{fd}||_F [' extractAfter(parts{p}, ', ') ']']);
    title(['Finite-difference error, ' extractBefore(parts{p}, ',')]);
    legend('forward difference', 'central difference', 'Location', 'north');
end
save_figure(fig, fileName);
end
