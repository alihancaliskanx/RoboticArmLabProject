function tests = test_traj_joint
tests = functiontests(localfunctions);
end

function setupOnce(~)
addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_paths();
end

function testCubicBoundaryConditions(testCase)
q0 = [0.2; -1];
qf = [1.4; 0.5];
tf = 2;
[t, q, qd, qdd] = traj_joint([q0 qf], tf, 3, 0.01);
verifyEqual(testCase, t([1 end]), [0 tf]);
verifyEqual(testCase, q(:, [1 end]), [q0 qf], 'AbsTol', 1e-12);
verifyEqual(testCase, qd(:, [1 end]), zeros(2), 'AbsTol', 1e-12);
verifyEqual(testCase, qdd(:, [1 end]), 6 * (qf - q0) / tf^2 .* [1 -1], 'AbsTol', 1e-12);
end

function testQuinticBoundaryConditions(testCase)
q0 = [0.2; -1];
qf = [1.4; 0.5];
[~, q, qd, qdd] = traj_joint([q0 qf], 2, 5, 0.01);
verifyEqual(testCase, q(:, [1 end]), [q0 qf], 'AbsTol', 1e-12);
verifyEqual(testCase, qd(:, [1 end]), zeros(2), 'AbsTol', 1e-12);
verifyEqual(testCase, qdd(:, [1 end]), zeros(2), 'AbsTol', 1e-12);
end

function testPeakSpeedOfRestToRestSegment(testCase)
dq = [1.2; -0.4];
tf = 2;
[~, ~, qd] = traj_joint([zeros(2, 1) dq], tf, 3, 0.01);
verifyEqual(testCase, max(abs(qd), [], 2), 1.5 * abs(dq) / tf, 'AbsTol', 1e-12);
[~, ~, qd] = traj_joint([zeros(2, 1) dq], tf, 5, 0.01);
verifyEqual(testCase, max(abs(qd), [], 2), 1.875 * abs(dq) / tf, 'AbsTol', 1e-12);
end

function testLastSampleAtFinalTime(testCase)
[t, q] = traj_joint([0 1], 1, 5, 0.3);
verifyEqual(testCase, t, [0 0.3 0.6 0.9 1], 'AbsTol', 1e-15);
verifyEqual(testCase, q(end), 1, 'AbsTol', 1e-12);
end

function testViaPointPassThrough(testCase)
for order = [3 5]
    [t, q, qd] = traj_joint([0 1 3], [1 2], order, 0.01);
    k = find(abs(t - 1) < 1e-12);
    verifyEqual(testCase, q(k), 1, 'AbsTol', 1e-12);
    verifyEqual(testCase, qd(k), 1, 'AbsTol', 1e-12);
    verifyEqual(testCase, q(end), 3, 'AbsTol', 1e-12);
end
end

function testViaSpeedIsMeanOfUnequalSlopes(testCase)
[t, ~, qd] = traj_joint([0 1 4], [0.5 2], 3, 0.01);
verifyEqual(testCase, qd(abs(t - 0.5) < 1e-12), (2 + 1.5) / 2, 'AbsTol', 1e-12);
end

function testViaSpeedZeroOnDirectionChange(testCase)
[t, ~, qd] = traj_joint([0 1 0.2], [1 1], 3, 0.01);
verifyEqual(testCase, qd(abs(t - 1) < 1e-12), 0, 'AbsTol', 1e-12);
end

function testSpeedContinuousAcrossVias(testCase)
rng(12);
Ts = 1e-3;
for order = [3 5]
    [~, ~, qd, qdd] = traj_joint(rand(6, 4) * 2 - 1, [0.7 1.1 0.9], order, Ts);
    verifyLessThanOrEqual(testCase, max(abs(diff(qd, 1, 2)), [], 2), max(abs(qdd), [], 2) * Ts * 1.01);
end
end

function testDerivativesConsistent(testCase)
rng(13);
Ts = 1e-4;
[t, q, qd, qdd] = traj_joint(rand(3, 3), [0.8 1.2], 5, Ts);
% The jerk jumps at the via point, so the central difference of qd is
% checked away from it.
inner = 2:size(q, 2) - 1;
inner = inner(abs(t(inner) - 0.8) > 1.5 * Ts);
dq = gradient(q, Ts);
dqd = gradient(qd, Ts);
verifyEqual(testCase, dq(:, inner), qd(:, inner), 'AbsTol', 1e-5);
verifyEqual(testCase, dqd(:, inner), qdd(:, inner), 'AbsTol', 1e-3);
end

function testRejectsInvalidInput(testCase)
verifyError(testCase, @() traj_joint([0 1], 1, 4, 0.01), 'traj_joint:order');
verifyError(testCase, @() traj_joint([0 1 2], 1, 3, 0.01), 'traj_joint:tSeg');
end
