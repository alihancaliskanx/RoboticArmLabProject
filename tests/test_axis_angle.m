function tests = test_axis_angle
tests = functiontests(localfunctions);
end

function setupOnce(~)
addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_paths();
end

function testRodriguesMatchesElementaryRotations(testCase)
R = pose_rotz(0.7);
verifyEqual(testCase, axis_angle_to_rot([0; 0; 1], 0.7), R(1:3, 1:3), 'AbsTol', 1e-15);
R = pose_roty(-1.2);
verifyEqual(testCase, axis_angle_to_rot([0; 1; 0], -1.2), R(1:3, 1:3), 'AbsTol', 1e-15);
end

function testRoundTripRandom(testCase)
rng(11);
for k = 1:50
    axis = randn(3, 1);
    axis = axis / norm(axis);
    angle = rand * pi;
    [a, th] = rot_to_axis_angle(axis_angle_to_rot(axis, angle));
    verifyEqual(testCase, th, angle, 'AbsTol', 1e-12);
    verifyEqual(testCase, a * th, axis * angle, 'AbsTol', 1e-12);
end
end

function testZeroRotation(testCase)
[a, th] = rot_to_axis_angle(eye(3));
verifyEqual(testCase, th, 0);
verifyEqual(testCase, norm(a), 1, 'AbsTol', 1e-15);
end

function testHalfTurn(testCase)
axis = [1; 2; -2] / 3;
[a, th] = rot_to_axis_angle(axis_angle_to_rot(axis, pi));
verifyEqual(testCase, th, pi, 'AbsTol', 1e-12);
verifyEqual(testCase, abs(a' * axis), 1, 'AbsTol', 1e-12);
end

function testNearHalfTurnKeepsAxisSign(testCase)
axis = [0.6; 0; 0.8];
angle = pi - 1e-7;
[a, th] = rot_to_axis_angle(axis_angle_to_rot(axis, angle));
verifyEqual(testCase, th, angle, 'AbsTol', 1e-9);
verifyEqual(testCase, a, axis, 'AbsTol', 1e-8);
end

function testTinyAngle(testCase)
axis = [0; -1; 0];
[a, th] = rot_to_axis_angle(axis_angle_to_rot(axis, 1e-9));
verifyEqual(testCase, a * th, axis * 1e-9, 'AbsTol', 1e-20);
end
