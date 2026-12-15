function tests = test_fk_mdh
tests = functiontests(localfunctions);
end

function setupOnce(~)
addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_paths();
end

function testPlanar2R(testCase)
MDH = [0 0 0 0; 0 0.5 0 0];
Ttool = pose_trans([0.3 0 0]);
rng(1);
for k = 1:20
    q = (rand(2, 1) - 0.5) * 2 * pi;
    T = fk_mdh(q, MDH, Ttool);
    expected = [0.5 * cos(q(1)) + 0.3 * cos(q(1) + q(2)); 0.5 * sin(q(1)) + 0.3 * sin(q(1) + q(2)); 0];
    verifyEqual(testCase, T(1:3, 4), expected, 'AbsTol', 1e-12);
end
end

function testPrismaticJoint(testCase)
MDH = [0 0 0.1 0; 0 0.2 0 0];
frames = mdh_frames([0.05; 0], MDH, 'PR');
verifyEqual(testCase, frames(1:3, 4, 1), [0; 0; 0.15], 'AbsTol', 1e-12);
verifyEqual(testCase, frames(1:3, 4, 2), [0.2; 0; 0.15], 'AbsTol', 1e-12);
end

function testEpsonZeroPoseMatchesRoboDK(testCase)
% RoboDK's Epson C8 at zero joints: arm along +y, flange at (0, 490, 802) mm,
% flange axes x = +z, y = +x, z = +y (measured with robot.SolveFK).
MDH = epson_c8_mdh();
frames = mdh_frames(zeros(6, 1), MDH);
verifyEqual(testCase, frames(1:3, 4, 5), [0; 0.410; 0.802], 'AbsTol', 1e-12);
T = fk_mdh(zeros(6, 1), MDH, eye(4));
verifyEqual(testCase, T(1:3, 4), [0; 0.490; 0.802], 'AbsTol', 1e-12);
verifyEqual(testCase, T(1:3, 1:3), [0 1 0; 0 0 1; 1 0 0], 'AbsTol', 1e-12);
end

function testSphericalWrist(testCase)
MDH = epson_c8_mdh();
rng(2);
q = (rand(6, 1) - 0.5) * 2;
ref = mdh_frames(q, MDH);
for k = 1:10
    q(4:6) = (rand(3, 1) - 0.5) * 2 * pi;
    frames = mdh_frames(q, MDH);
    verifyEqual(testCase, frames(1:3, 4, 5), ref(1:3, 4, 5), 'AbsTol', 1e-12);
end
end

function testMaximumWristReach(testCase)
MDH = epson_c8_mdh();
negReach = @(q3) -horizontalWristDistance([0 pi / 2 q3 0 0 0], MDH);
[~, fval] = fminbnd(negReach, -pi, pi, optimset('TolX', 1e-10));
verifyEqual(testCase, -fval, 0.1 + 0.3 + hypot(0.03, 0.31), 'AbsTol', 1e-6);
end

function testRowAndColumnInput(testCase)
MDH = epson_c8_mdh();
q = [0.1 -0.2 0.3 -0.4 0.5 -0.6];
Ttool = pose_trans([0 0 0.2]);
verifyEqual(testCase, fk_mdh(q, MDH, Ttool), fk_mdh(q', MDH, Ttool), 'AbsTol', 1e-15);
end

function testJointTypesCaseInsensitive(testCase)
MDH = [0 0 0.1 0; 0 0.2 0 0];
verifyEqual(testCase, mdh_frames([0.05; 0.3], MDH, 'pr'), mdh_frames([0.05; 0.3], MDH, 'PR'));
end

function testJointTypesValidated(testCase)
MDH = [0 0 0.1 0; 0 0.2 0 0];
verifyError(testCase, @() mdh_frames([0; 0], MDH, 'R'), 'mdh_frames:jointTypes');
verifyError(testCase, @() mdh_frames([0; 0], MDH, 'RX'), 'mdh_frames:jointTypes');
verifyError(testCase, @() mdh_frames([0; 0; 0], MDH), 'mdh_frames:q');
end

function d = horizontalWristDistance(q, MDH)
frames = mdh_frames(q, MDH);
d = norm(frames(1:2, 4, 5));
end
