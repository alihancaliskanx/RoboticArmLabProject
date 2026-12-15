function [t, q, qd, qdd] = traj_joint(qPoints, tSeg, order, Ts)
% TRAJ_JOINT  Joint-space trajectory of cubic or quintic polynomial segments.
%   [t, q, qd, qdd] = traj_joint(qPoints, tSeg, order, Ts)
%   Inputs:
%     qPoints  N x K joint values, rad; columns are the start point, the via
%              points and the end point (K >= 2)
%     tSeg     1 x (K-1) segment durations, s
%     order    3 (cubic) or 5 (quintic)
%     Ts       sampling time, s; the last sample is placed at sum(tSeg)
%   Outputs:
%     t        1 x M sample times, s
%     q        N x M joint positions, rad
%     qd       N x M joint velocities, rad/s
%     qdd      N x M joint accelerations, rad/s^2
%   Boundary conditions of segment j (duration T, local time tau in [0, T]):
%     q(0) = q_j,  q(T) = q_{j+1},  qd(0) = v_j,  qd(T) = v_{j+1}
%     quintic also: qdd(0) = qdd(T) = 0
%   v = 0 at the start and the end. At a via point v is the mean of the
%   slopes of the two adjacent segments when they have the same sign, and 0
%   when the joint changes direction there. Velocity is continuous at the
%   via points; the cubic acceleration jumps there and at the start and end.
assert(ismember(order, [3 5]), 'traj_joint:order', 'order must be 3 (cubic) or 5 (quintic).');
assert(numel(tSeg) == size(qPoints, 2) - 1, 'traj_joint:tSeg', 'tSeg needs one duration per segment.');
nPoints = size(qPoints, 2);
tSeg = tSeg(:)';

slope = diff(qPoints, 1, 2) ./ tSeg;
v = zeros(size(qPoints));
for j = 2:nPoints - 1
    same = sign(slope(:, j - 1)) == sign(slope(:, j)) & slope(:, j) ~= 0;
    v(same, j) = (slope(same, j - 1) + slope(same, j)) / 2;
end

tb = [0, cumsum(tSeg)];
nSamples = ceil(tb(end) / Ts - 1e-9);
t = min((0:nSamples) * Ts, tb(end));
seg = discretize(t, tb);

N = size(qPoints, 1);
q = zeros(N, numel(t));
qd = q;
qdd = q;
for j = 1:nPoints - 1
    [P, dP, ddP] = basis([0; tSeg(j)], order);
    if order == 3
        M = [P(1, :); dP(1, :); P(2, :); dP(2, :)];
        b = [qPoints(:, j)'; v(:, j)'; qPoints(:, j + 1)'; v(:, j + 1)'];
    else
        M = [P(1, :); dP(1, :); ddP(1, :); P(2, :); dP(2, :); ddP(2, :)];
        b = [qPoints(:, j)'; v(:, j)'; zeros(1, N); qPoints(:, j + 1)'; v(:, j + 1)'; zeros(1, N)];
    end
    C = M \ b;
    idx = seg == j;
    [P, dP, ddP] = basis(t(idx)' - tb(j), order);
    q(:, idx) = (P * C)';
    qd(:, idx) = (dP * C)';
    qdd(:, idx) = (ddP * C)';
end
end

function [P, dP, ddP] = basis(tau, order)
% BASIS  Polynomial basis and its derivatives at local times tau (column, s).
%   Row k of P is [1 tau_k tau_k^2 ... tau_k^order]; dP and ddP are the
%   first and second time derivatives.
e = 0:order;
P = tau .^ e;
dP = [zeros(numel(tau), 1), e(2:end) .* tau .^ (e(2:end) - 1)];
ddP = [zeros(numel(tau), 2), e(3:end) .* (e(3:end) - 1) .* tau .^ (e(3:end) - 2)];
end
