function tests = test_station_robodk
% Tests that need a running RoboDK; they are skipped when RoboDK is not reachable.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_paths();
try
    rdk_connect();
catch err
    if ~strcmp(err.identifier, 'rdk_connect:notRunning')
        rethrow(err);
    end
    assumeFail(testCase, err.message);
end
testCase.TestData.cfg = project_config();
testCase.TestData.ctx = open_station(testCase.TestData.cfg);
end

function testPainterFoundByExactName(testCase)
verifyEqual(testCase, testCase.TestData.ctx.robot.Name(), testCase.TestData.cfg.robots.painter.name);
end

function testToolPoseMatchesConfig(testCase)
verifyEqual(testCase, testCase.TestData.ctx.T_tool, testCase.TestData.cfg.robots.painter.toolPose, 'AbsTol', 1e-9);
end

function testRoboDKFramesGiveSameMdh(testCase)
% RoboDK keeps the 90 deg turn of the Epson C8 in a base offset; epson_c8_mdh
% keeps it in theta_offset_1. Both give the same chain.
[MDH_rdk, sense, residual, T_base] = rdk_mdh_from_frames(testCase.TestData.ctx.robot);
verifyEqual(testCase, T_base, pose_rotz(pi / 2), 'AbsTol', 1e-12);
MDH_rdk(1, 4) = MDH_rdk(1, 4) + pi / 2;
MDH = epson_c8_mdh();
verifyEqual(testCase, MDH_rdk(:, 2:3), MDH(:, 2:3), 'AbsTol', 1e-9);
angleDiff = MDH_rdk(:, [1 4]) - MDH(:, [1 4]);
verifyEqual(testCase, atan2(sin(angleDiff), cos(angleDiff)), zeros(6, 2), 'AbsTol', 1e-9);
verifyEqual(testCase, sense, testCase.TestData.cfg.c8.jointSense);
verifyLessThan(testCase, residual, 1e-9);
end

function testFkValidationErrorsAreTiny(testCase)
tbl = task2_fk_validation(testCase.TestData.ctx, testCase.TestData.cfg);
verifyGreaterThanOrEqual(testCase, height(tbl), 5);
verifyLessThan(testCase, max([tbl.pos_err_solvefk_mm; tbl.pos_err_pose_mm]), 1e-6);
verifyLessThan(testCase, max([tbl.ang_err_solvefk_deg; tbl.ang_err_pose_deg]), 1e-6);
end

function testRoboDKFrameJacobianMatchesGeometric(testCase)
ctx = testCase.TestData.ctx;
MDH = epson_c8_mdh();
lim = testCase.TestData.cfg.c8.jointLimits;
rng(8);
for k = 1:5
    q = ctx.jointSense .* (lim(:, 1) + rand(6, 1) .* (lim(:, 2) - lim(:, 1)));
    verifyEqual(testCase, jacobian_numeric_robodk(ctx.robot, q, ctx.jointSense), ...
        jacobian_geometric(q, MDH, ctx.T_tool), 'AbsTol', 1e-9);
end
end

function testJointLimitsMatchDatasheet(testCase)
[lo, hi] = testCase.TestData.ctx.robot.JointLimits();
verifyEqual(testCase, [lo(:) hi(:)], rad2deg(testCase.TestData.cfg.c8.jointLimits), 'AbsTol', 1e-9);
end

function testSolveIkRoundTrip(testCase)
ctx = testCase.TestData.ctx;
MDH = epson_c8_mdh();
lim = testCase.TestData.cfg.c8.jointLimitsMdh;
rng(9);
for k = 1:5
    q = lim(:, 1) + (0.2 + 0.6 * rand(6, 1)) .* (lim(:, 2) - lim(:, 1));
    T = fk_mdh(q, MDH, ctx.T_tool);
    q_ik = rdk_solve_ik(ctx.robot, T, ctx.T_tool, q + 0.01, ctx.jointSense);
    verifyEqual(testCase, q_ik, q, 'AbsTol', 1e-6);
end
end

function testSolveIkUnreachableIsEmpty(testCase)
ctx = testCase.TestData.ctx;
verifyEmpty(testCase, rdk_solve_ik(ctx.robot, pose_trans([5 0 0]), ctx.T_tool, zeros(6, 1), ctx.jointSense));
end

function testPlayEndsAtLastColumn(testCase)
ctx = testCase.TestData.ctx;
Q = [zeros(6, 1), [0.2; 0.1; -0.3; 0.4; 0.5; -0.6]];
rdk_play(ctx.robot, Q, ctx.jointSense, 0.01);
T = pose_rdk2si(ctx.robot.SolveFK(ctx.robot.Joints()) * ctx.robot.PoseTool());
[dPos, dAng] = pose_error(T, fk_mdh(Q(:, end), epson_c8_mdh(), ctx.T_tool));
verifyLessThan(testCase, [dPos dAng], [1e-9 1e-9]);
ctx.robot.setJoints(zeros(1, 6));
end
