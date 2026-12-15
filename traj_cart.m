function res = traj_cart(q0, T_goal, tf, Ts, MDH, T_tool, opts)
% TRAJ_CART  Straight-line Cartesian TCP path followed by resolved-rate control.
%   res = traj_cart(q0, T_goal, tf, Ts, MDH, T_tool, opts)
%   Inputs:
%     q0      start joint values, N-vector, rad (MDH joint coordinates)
%     T_goal  goal TCP pose in the base frame, 4x4, m
%     tf      duration, s
%     Ts      sampling (integration) time, s
%     MDH     N x 4 table [alpha_{i-1} (rad), a_{i-1} (m), d_i (m),
%             theta_offset_i (rad)]
%     T_tool  flange to TCP transform, 4x4, m
%     opts    struct, all fields optional:
%       order        3 or 5: cubic or quintic time scaling s(t) (default 5)
%       orientation  'interpolate' (default): R_d(s) = R0 * Rot(k, s*theta)
%                    with (k, theta) the axis and angle of R0' * R_goal,
%                    equivalent to quaternion SLERP; 'constant': R_d = R0
%                    and the rotation of T_goal is ignored
%       K            feedback gain, 1/s (default 0 = open loop, > 0 = CLIK)
%       solver       'inverse' (default): qd = J \ x; 'dls': damped least
%                    squares qd = J' * ((J*J' + lambda^2*I) \ x)
%       lambda       DLS damping (default 0.02)
%   Output (struct), M samples:
%     t        1 x M time, s
%     q        N x M joint values, rad
%     qd       N x M joint velocities, rad/s
%     T_d      4 x 4 x M desired TCP poses, m
%     p        3 x M actual TCP positions, m
%     pos_err  1 x M |p_d - p|, m
%     ang_err  1 x M angle of R_d * R', rad
%   Desired path: p_d = p0 + s(t) * (p_goal - p0). Desired twist
%   xd = [s_dot * (p_goal - p0); s_dot * theta * R0 * k]. At each sample
%   x = xd + K * e with e = [p_d - p; axis * angle of R_d * R'], the joint
%   velocity is solved from J(q) * qd = x with the geometric Jacobian at the
%   TCP (equal to jacobian_analytic for the Epson C8 with the paint gun
%   T_tool) and integrated with the
%   explicit Euler method, q(k+1) = q(k) + Ts * qd(k).
if nargin < 7
    opts = struct();
end
defaults = struct('order', 5, 'orientation', 'interpolate', 'K', 0, 'solver', 'inverse', 'lambda', 0.02);
names = fieldnames(defaults);
for i = 1:numel(names)
    if ~isfield(opts, names{i})
        opts.(names{i}) = defaults.(names{i});
    end
end
orientation = validatestring(opts.orientation, {'interpolate', 'constant'});
solver = validatestring(opts.solver, {'inverse', 'dls'});

q0 = q0(:);
T0 = fk_mdh(q0, MDH, T_tool);
p0 = T0(1:3, 4);
R0 = T0(1:3, 1:3);
dp = T_goal(1:3, 4) - p0;
if strcmp(orientation, 'interpolate')
    [k, theta] = rot_to_axis_angle(R0' * T_goal(1:3, 1:3));
else
    k = [0; 0; 1];
    theta = 0;
end
[t, s, sd] = traj_joint([0 1], tf, opts.order, Ts);

M = numel(t);
n = numel(q0);
res.t = t;
res.q = zeros(n, M);
res.qd = zeros(n, M);
res.T_d = zeros(4, 4, M);
res.p = zeros(3, M);
res.pos_err = zeros(1, M);
res.ang_err = zeros(1, M);
res.q(:, 1) = q0;
for i = 1:M
    q = res.q(:, i);
    R_d = R0 * axis_angle_to_rot(k, s(i) * theta);
    p_d = p0 + s(i) * dp;
    res.T_d(:, :, i) = [R_d, p_d; 0 0 0 1];
    xd = [sd(i) * dp; sd(i) * theta * (R0 * k)];

    T = fk_mdh(q, MDH, T_tool);
    [axis, angle] = rot_to_axis_angle(R_d * T(1:3, 1:3)');
    e = [p_d - T(1:3, 4); axis * angle];
    J = jacobian_geometric(q, MDH, T_tool);
    x = xd + opts.K * e;
    if strcmp(solver, 'inverse')
        res.qd(:, i) = J \ x;
    else
        res.qd(:, i) = J' * ((J * J' + opts.lambda^2 * eye(6)) \ x);
    end
    res.p(:, i) = T(1:3, 4);
    res.pos_err(i) = norm(e(1:3));
    res.ang_err(i) = angle;
    if i < M
        res.q(:, i + 1) = q + (t(i + 1) - t(i)) * res.qd(:, i);
    end
end
end
