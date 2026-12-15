function J_sym = task3_jacobian_analytic(cfg)
% TASK3_JACOBIAN_ANALYTIC  Task 3: symbolic geometric Jacobian and its export.
%   J_sym = task3_jacobian_analytic(cfg)
%   Input:
%     cfg    struct from project_config
%   Output:
%     J_sym  6 x 6 symbolic Jacobian (see derive_jacobian)
%   Regenerates jacobian_analytic.m, checks it against jacobian_geometric at
%   random configurations, prints the column structure of wrist joint 6 and
%   demonstrates the general jointTypes function on a SCARA (RRPR) chain.
%   Stops with an error if a check fails.
tic;
J_sym = derive_jacobian(cfg);
fprintf('\nTask 3: symbolic Jacobian derived and exported in %.1f s\n', toc);

MDH = epson_c8_mdh();
rng(3);
worst = 0;
for k = 1:20
    q = (rand(6, 1) - 0.5) * 2 * pi;
    worst = max(worst, norm(jacobian_analytic(q) - jacobian_geometric(q, MDH, cfg.robots.painter.toolPose), 'fro'));
end
fprintf('jacobian_analytic vs jacobian_geometric, 20 random q: max Frobenius difference %.2e\n', worst);
assert(worst < 1e-10, 'jacobian_analytic does not match jacobian_geometric.');

fprintf('Revolute column structure: J_i = [z_i x (p_tool - p_i); z_i]\n');
fprintf('Column 6 (w part is z_6, v part is z_6 x (p_tool - p_6)):\n');
disp(simplify(J_sym(:, 6)));

scara_demo();
end

function scara_demo()
% SCARA_DEMO  Jacobian of a SCARA (RRPR) chain with the general jointTypes function.
%   Links 0.30 m and 0.25 m in the horizontal plane, joint 3 slides along the
%   vertical z_3 axis, joint 4 turns the tool. Prints J at one configuration
%   and checks every column against finite differences of the chain's own
%   forward kinematics (m, rad).
MDH = [0, 0,    0.40, 0;
       0, 0.30, 0,    0;
       0, 0.25, 0,    0;
       0, 0,    0,    0];
types = 'RRPR';
q = [0.4; -0.9; 0.05; 0.3];
J = jacobian_geometric(q, MDH, eye(4), types);

h = 1e-7;
Jfd = zeros(6, 4);
T0 = mdh_frames(q, MDH, types);
T0 = T0(:, :, end);
for i = 1:4
    e = zeros(4, 1);
    e(i) = h;
    T = mdh_frames(q + e, MDH, types);
    T = T(:, :, end);
    dR = T(1:3, 1:3) * T0(1:3, 1:3)';
    Jfd(:, i) = [T(1:3, 4) - T0(1:3, 4); dR(3, 2) - dR(2, 3); dR(1, 3) - dR(3, 1); dR(2, 1) - dR(1, 2)] / h;
    Jfd(4:6, i) = Jfd(4:6, i) / 2;
end
fprintf('\nSCARA (RRPR) Jacobian at q = %s (rad, rad, m, rad):\n', mat2str(q'));
disp(J);
fprintf('Prismatic column 3 = [z_3; 0] = %s; max difference to finite differences %.2e\n', ...
    mat2str(J(:, 3)', 3), max(abs(J(:) - Jfd(:))));
assert(max(abs(J(:) - Jfd(:))) < 1e-5, 'SCARA Jacobian does not match finite differences.');
end
