function result = task1_mdh(ctx, cfg)
% TASK1_MDH  Task 1: Epson C8 Modified DH table, tool transform and comparison with RoboDK.
%   result = task1_mdh(ctx, cfg)
%   Inputs:
%     ctx  struct from open_station
%     cfg  struct from project_config
%   Output (struct):
%     result.MDH         own MDH table, 6 x 4 [rad m m rad]
%     result.MDH_rdk     table read from RoboDK's link frames, 6 x 4 [rad m m rad]
%     result.T_base_rdk  RoboDK's internal base offset, 4x4, m
%     result.sense       RoboDK joint senses, 6 x 1
%     result.T_tool      flange to paint gun TCP (6T_tool), 4x4, m
%   Writes results/task1_mdh_comparison.csv, results/task1_mdh_summary.txt
%   and results/task1_frames.png. Stops with an error if RoboDK's frames do
%   not follow the MDH form or do not reproduce the own table.
MDH = epson_c8_mdh();
[MDH_rdk, sense, residual, T_base] = rdk_mdh_from_frames(ctx.robot);
MDH_rdk = round(MDH_rdk, 12);
MDH_rdk(MDH_rdk == 0) = 0;
baseTurn = atan2(T_base(2, 1), T_base(1, 1));

folded = MDH_rdk;
folded(1, 4) = folded(1, 4) + baseTurn;
assert(residual < 1e-9, 'RoboDK link frames do not follow the MDH form (residual %.3g).', residual);
assert(max(abs(folded(:) - MDH(:))) < 1e-9, 'RoboDK frames do not reproduce epson_c8_mdh.');

tbl = table((1:6)', MDH(:, 1), MDH(:, 2), MDH(:, 3), MDH(:, 4), ...
    MDH_rdk(:, 1), MDH_rdk(:, 2), MDH_rdk(:, 3), MDH_rdk(:, 4), sense, ...
    'VariableNames', {'joint', 'alpha_prev_rad', 'a_prev_m', 'd_m', 'theta_offset_rad', ...
    'rdk_alpha_prev_rad', 'rdk_a_prev_m', 'rdk_d_m', 'rdk_theta_offset_rad', 'rdk_joint_sense'});
writetable(tbl, fullfile(cfg.paths.results, 'task1_mdh_comparison.csv'));

[dPos, dAng] = pose_error(cfg.robots.painter.toolPose, ctx.T_tool);
summary = {
    'Task 1: Epson C8 Modified DH table compared with RoboDK''s model'
    sprintf('RoboDK link frames follow the MDH form: largest deviation %.2e.', residual)
    'alpha, a and d are identical in both tables.'
    sprintf(['theta_offset_1: own table %.6f rad, RoboDK %.6f rad. RoboDK keeps a base offset ' ...
        'Rz(%.6f rad) instead. Rotations about z add, Rz(b)*Rz(theta_1) = Rz(theta_1 + b), so ' ...
        'both put the arm along +y at zero joints.'], MDH(1, 4), MDH_rdk(1, 4), baseTurn)
    sprintf(['Joint senses %s: RoboDK''s positive directions of joints 2-6 turn opposite to the ' ...
        'MDH z axes, so q_MDH = sense .* q_RoboDK.'], mat2str(sense'))
    '6T_tool (paint gun TCP), m:'
    sprintf('  %9.6f %9.6f %9.6f %9.6f\n', ctx.T_tool')
    sprintf('6T_tool config vs RoboDK PoseTool: %.2e m, %.2e rad', dPos, dAng)};
fid = fopen(fullfile(cfg.paths.results, 'task1_mdh_summary.txt'), 'w');
fprintf(fid, '%s\n', summary{:});
fclose(fid);

fprintf('\n');
disp(tbl);
fprintf('%s\n', summary{:});

plot_frames(MDH, ctx.T_tool, fullfile(cfg.paths.results, 'task1_frames.png'));

result = struct('MDH', MDH, 'MDH_rdk', MDH_rdk, 'T_base_rdk', T_base, 'sense', sense, 'T_tool', ctx.T_tool);
end

function plot_frames(MDH, T_tool, fileName)
% PLOT_FRAMES  Draw MDH frames 0..6 and the TCP at zero joints.
%   Inputs:
%     MDH       6 x 4 MDH table (rad, m)
%     T_tool    flange to TCP transform, 4x4, m
%     fileName  output image path (char)
%   Axes are 0.08 m long: x red, y green, z blue. Frames that share an origin
%   (4 and 5 at the wrist centre) get one combined label.
frames = mdh_frames(zeros(6, 1), MDH);
T = cat(3, eye(4), frames, frames(:, :, end) * T_tool);
fig = make_figure();
hold on;
origins = squeeze(T(1:3, 4, :));
hLink = plot3(origins(1, :), origins(2, :), origins(3, :), 'k-', 'LineWidth', 1.5);
colors = 'rgb';
hAxis = gobjects(1, 3);
names = [arrayfun(@(i) sprintf('%d', i), 0:6, 'UniformOutput', false), {'TCP'}];
for k = 1:size(T, 3)
    for ax = 1:3
        tip = T(1:3, 4, k) + 0.08 * T(1:3, ax, k);
        hAxis(ax) = plot3([T(1, 4, k) tip(1)], [T(2, 4, k) tip(2)], [T(3, 4, k) tip(3)], colors(ax), 'LineWidth', 2);
    end
    same = find(vecnorm(origins(:, 1:k - 1) - origins(:, k)) < 1e-9, 1);
    if isempty(same)
        shared = vecnorm(origins - origins(:, k)) < 1e-9;
        label = ['\{' strjoin(names(shared), ',') '\}'];
        text(T(1, 4, k) + 0.02, T(2, 4, k), T(3, 4, k) + 0.04, label, 'FontSize', 11);
    end
end
legend([hLink, hAxis], {'links', 'x axis', 'y axis', 'z axis'}, 'Location', 'northeast');
pad = 0.12;
xlim([min(origins(1, :)) - pad, max(origins(1, :)) + pad]);
ylim([min(origins(2, :)) - pad, max(origins(2, :)) + pad]);
zlim([min(origins(3, :)) - pad, max(origins(3, :)) + pad]);
daspect([1 1 1]);
grid on;
view(135, 20);
xlabel('x [m]');
ylabel('y [m]');
zlabel('z [m]');
title('Epson C8 Modified DH frames at q = 0');
save_figure(fig, fileName);
end
