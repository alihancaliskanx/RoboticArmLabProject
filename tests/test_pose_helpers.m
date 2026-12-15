function tests = test_pose_helpers
tests = functiontests(localfunctions);
end

function setupOnce(~)
addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_paths();
end

function testRotz(testCase)
verifyEqual(testCase, pose_rotz(pi / 2) * [1 0 0 1]', [0 1 0 1]', 'AbsTol', 1e-12);
end

function testRotx(testCase)
verifyEqual(testCase, pose_rotx(pi / 2) * [0 1 0 1]', [0 0 1 1]', 'AbsTol', 1e-12);
end

function testRoty(testCase)
verifyEqual(testCase, pose_roty(pi / 2) * [0 0 1 1]', [1 0 0 1]', 'AbsTol', 1e-12);
end

function testTrans(testCase)
verifyEqual(testCase, pose_trans([0.1 0.2 0.3]) * [0 0 0 1]', [0.1 0.2 0.3 1]', 'AbsTol', 1e-15);
end

function testErrorIdentical(testCase)
T = pose_trans([0.1 -0.2 0.3]) * pose_rotz(0.4);
[dPos, dAng] = pose_error(T, T);
verifyEqual(testCase, [dPos dAng], [0 0], 'AbsTol', 1e-12);
end

function testErrorTinyRotationIsReal(testCase)
[~, dAng] = pose_error(eye(4), pose_rotz(1e-9));
verifyTrue(testCase, isreal(dAng));
verifyLessThan(testCase, dAng, 1e-6);
end

function testErrorKnownValues(testCase)
[dPos, dAng] = pose_error(eye(4), pose_trans([0.003 0.004 0]) * pose_rotx(0.1));
verifyEqual(testCase, [dPos dAng], [0.005 0.1], 'AbsTol', 1e-12);
end

function testSi2Rdk(testCase)
R = pose_roty(0.2);
T = pose_si2rdk(pose_trans([0.1 0.2 0.3]) * R);
verifyEqual(testCase, T(1:3, 4), [100; 200; 300], 'AbsTol', 1e-9);
verifyEqual(testCase, T(1:3, 1:3), R(1:3, 1:3), 'AbsTol', 1e-15);
end

function testRoundTrip(testCase)
T = pose_trans([0.25 -0.1 0.6]) * pose_rotz(0.7) * pose_rotx(-0.3);
verifyEqual(testCase, pose_rdk2si(pose_si2rdk(T)), T, 'AbsTol', 1e-12);
end
