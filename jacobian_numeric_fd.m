function J = jacobian_numeric_fd(q, MDH, T_tool, delta, scheme)
% JACOBIAN_NUMERIC_FD  Geometric Jacobian by finite differences of fk_mdh.
%   J = jacobian_numeric_fd(q, MDH, T_tool, delta, scheme)
%   Inputs:
%     q       joint angles, N-vector, rad (all joints revolute)
%     MDH     N x 4 table [alpha_{i-1} (rad), a_{i-1} (m), d_i (m),
%             theta_offset_i (rad)]
%     T_tool  flange to TCP transform, 4x4, m
%     delta   joint step, rad. Default: 1e-6.
%     scheme  'forward' (default) or 'central'
%   Output:
%     J       6 x N in the base frame at the TCP, rows [v; w] as in
%             jacobian_analytic.
%             v: change of the TCP position per rad of joint i (m/rad);
%                truncation error O(delta) forward, O(delta^2) central.
%             w: axial vector of the antisymmetric part of dR = R(q+) * R(q-)'
%                divided by the step (rad/rad). Moving one joint turns the TCP
%                about a fixed axis, so dR is exactly a rotation by the step
%                angle phi about z_i and w = sin(phi)/phi * z_i: the error is
%                O(delta^2) for both schemes, and the central scheme (phi =
%                2*delta) has four times the forward error.
if nargin < 4
    delta = 1e-6;
end
if nargin < 5
    scheme = 'forward';
end
scheme = validatestring(scheme, {'forward', 'central'});
q = q(:);
n = numel(q);
J = zeros(6, n);
T0 = fk_mdh(q, MDH, T_tool);
for i = 1:n
    e = zeros(n, 1);
    e(i) = delta;
    Tp = fk_mdh(q + e, MDH, T_tool);
    if strcmp(scheme, 'central')
        Tm = fk_mdh(q - e, MDH, T_tool);
        step = 2 * delta;
    else
        Tm = T0;
        step = delta;
    end
    dR = Tp(1:3, 1:3) * Tm(1:3, 1:3)';
    w = [dR(3, 2) - dR(2, 3); dR(1, 3) - dR(3, 1); dR(2, 1) - dR(1, 2)] / 2;
    J(:, i) = [Tp(1:3, 4) - Tm(1:3, 4); w] / step;
end
end
