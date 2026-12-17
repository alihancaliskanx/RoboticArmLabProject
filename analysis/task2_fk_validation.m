function tbl = task2_fk_validation(ctx, cfg)
% TASK2_FK_VALIDATION  Task 2: compare fk_mdh with RoboDK in fixed configurations.
%   tbl = task2_fk_validation(ctx, cfg)
%   Inputs:
%     ctx  struct from open_station (robot with paint gun as active tool)
%     cfg  struct from project_config
%   Output:
%     tbl  table, one row per configuration: RoboDK joints (deg), MDH joints
%          (rad), TCP position from fk_mdh (m), position error (m) and
%          orientation error (rad) against robot.SolveFK * robot.PoseTool and
%          against robot.Pose after robot.setJoints
%   Writes results/task2_fk_validation.csv. The robot is left at zero joints.
%   Stops with an error if a position error exceeds 1e-9 m or an orientation
%   error 1e-8 rad.
jointsDeg = [  0    0    0    0    0    0;
              30  -20   40   10  -30   45;
             -90   15   60  -45   60  -90;
             120  -60  120   90  -45  180;
             -45   30  -30 -120  100 -270;
             200 -140  190 -190 -130  350];
MDH = epson_c8_mdh();
robot = ctx.robot;
toolRdk = robot.PoseTool();

n = size(jointsDeg, 1);
qMdh = zeros(n, 6);
tcp = zeros(n, 3);
err = zeros(n, 4);
for k = 1:n
    q = joints_rdk2mdh(jointsDeg(k, :), ctx.jointSense);
    T = fk_mdh(q, MDH, ctx.T_tool);
    T_solveFk = pose_rdk2si(robot.SolveFK(jointsDeg(k, :)) * toolRdk);
    robot.setJoints(jointsDeg(k, :));
    T_pose = pose_rdk2si(robot.Pose());
    [dp1, da1] = pose_error(T, T_solveFk);
    [dp2, da2] = pose_error(T, T_pose);
    qMdh(k, :) = q';
    tcp(k, :) = T(1:3, 4)';
    err(k, :) = [dp1, da1, dp2, da2];
end
robot.setJoints(zeros(1, 6));

tbl = table((1:n)', jointsDeg, qMdh, tcp, err(:, 1), err(:, 2), err(:, 3), err(:, 4), ...
    'VariableNames', {'config', 'joints_robodk_deg', 'q_mdh_rad', 'tcp_m', ...
    'pos_err_solvefk_m', 'ang_err_solvefk_rad', 'pos_err_pose_m', 'ang_err_pose_rad'});
writetable(tbl, fullfile(cfg.paths.results, 'task2_fk_validation.csv'));

fprintf('\nTask 2: fk_mdh vs RoboDK (paint gun TCP)\n');
fprintf('%6s %12s %12s %12s %12s\n', 'config', 'SolveFK m', 'SolveFK rad', 'Pose m', 'Pose rad');
fprintf('%6d %12.3e %12.3e %12.3e %12.3e\n', [(1:n)', err]');
assert(max(err(:, [1 3]), [], 'all') < 1e-9 && max(err(:, [2 4]), [], 'all') < 1e-8, ...
    'fk_mdh differs from RoboDK by more than 1e-9 m or 1e-8 rad.');
end
