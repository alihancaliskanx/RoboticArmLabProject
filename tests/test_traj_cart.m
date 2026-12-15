function tests = test_traj_cart
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_paths();
cfg = project_config();
MDH = epson_c8_mdh();
T_tool = cfg.robots.painter.toolPose;
q0 = [0.3; 0.4; -0.6; 0.5; 0.9; -0.3];
T0 = fk_mdh(q0, MDH, T_tool);
T_goal = pose_trans([0.1 -0.15 0.05]) * T0;
T_goal(1:3, 1:3) = axis_angle_to_rot([0; 0.6; 0.8], 0.4) * T0(1:3, 1:3);
testCase.TestData.MDH = MDH;
testCase.TestData.T_tool = T_tool;
testCase.TestData.q0 = q0;
testCase.TestData.T0 = T0;
testCase.TestData.T_goal = T_goal;
end

function res = run_path(testCase, tf, Ts, opts)
d = testCase.TestData;
res = traj_cart(d.q0, d.T_goal, tf, Ts, d.MDH, d.T_tool, opts);
end

function testOutputSizes(testCase)
res = run_path(testCase, 1, 0.01, struct());
M = numel(res.t);
verifySize(testCase, res.q, [6 M]);
verifySize(testCase, res.qd, [6 M]);
verifySize(testCase, res.T_d, [4 4 M]);
verifySize(testCase, res.p, [3 M]);
verifySize(testCase, res.pos_err, [1 M]);
verifySize(testCase, res.ang_err, [1 M]);
end

function testDesiredPathIsStraightBetweenEndPoses(testCase)
res = run_path(testCase, 1, 0.01, struct());
verifyEqual(testCase, res.T_d(:, :, 1), testCase.TestData.T0, 'AbsTol', 1e-12);
verifyEqual(testCase, res.T_d(:, :, end), testCase.TestData.T_goal, 'AbsTol', 1e-12);
p0 = testCase.TestData.T0(1:3, 4);
u = testCase.TestData.T_goal(1:3, 4) - p0;
offLine = cross(squeeze(res.T_d(1:3, 4, :)) - p0, repmat(u, 1, numel(res.t)));
verifyLessThan(testCase, max(vecnorm(offLine)), 1e-12);
end

function testClikTracksPath(testCase)
res = run_path(testCase, 1, 1e-3, struct('K', 20));
open = run_path(testCase, 1, 1e-3, struct('K', 0));
verifyLessThan(testCase, max(res.pos_err), 1e-4);
verifyLessThan(testCase, max(res.ang_err), 1e-3);
verifyLessThan(testCase, res.pos_err(end), open.pos_err(end) / 10);
end

function testOpenLoopErrorIsFirstOrderInTs(testCase)
coarse = run_path(testCase, 1, 0.01, struct('K', 0));
fine = run_path(testCase, 1, 0.005, struct('K', 0));
ratio = coarse.pos_err(end) / fine.pos_err(end);
verifyGreaterThan(testCase, ratio, 1.6);
verifyLessThan(testCase, ratio, 2.4);
end

function testConstantOrientationIgnoresGoalRotation(testCase)
res = run_path(testCase, 1, 1e-3, struct('K', 20, 'orientation', 'constant'));
R0 = testCase.TestData.T0(1:3, 1:3);
verifyEqual(testCase, res.T_d(1:3, 1:3, end), R0, 'AbsTol', 1e-12);
verifyLessThan(testCase, max(res.ang_err), 1e-5);
end

function testDlsWithoutDampingEqualsInverse(testCase)
ref = run_path(testCase, 1, 0.01, struct('K', 5));
dls = run_path(testCase, 1, 0.01, struct('K', 5, 'solver', 'dls', 'lambda', 0));
verifyEqual(testCase, dls.q, ref.q, 'AbsTol', 1e-9);
end

function testDlsMatchesSvdForm(testCase)
% One DLS step from q0 with K = 0: qd = sum_i sigma_i / (sigma_i^2 + lambda^2) * v_i * u_i' * xd.
d = testCase.TestData;
lambda = 0.3;
res = run_path(testCase, 1, 0.01, struct('solver', 'dls', 'lambda', lambda));
[t, s, sd] = traj_joint([0 1], 1, 5, 0.01);
[axis, theta] = rot_to_axis_angle(d.T0(1:3, 1:3)' * d.T_goal(1:3, 1:3));
k = 3;
xd = [sd(k) * (d.T_goal(1:3, 4) - d.T0(1:3, 4)); sd(k) * theta * d.T0(1:3, 1:3) * axis];
[U, S, V] = svd(jacobian_geometric(res.q(:, k), d.MDH, d.T_tool));
sigma = diag(S);
verifyEqual(testCase, t(k), 0.02, 'AbsTol', 1e-15);
verifyGreaterThan(testCase, s(k), 0);
verifyEqual(testCase, res.qd(:, k), V * ((sigma ./ (sigma.^2 + lambda^2)) .* (U' * xd)), 'AbsTol', 1e-12);
end

function testRejectsUnknownSolver(testCase)
verifyError(testCase, @() run_path(testCase, 1, 0.01, struct('solver', 'pinv')), 'MATLAB:unrecognizedStringChoice');
end
