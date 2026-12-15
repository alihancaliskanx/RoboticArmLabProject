function tests = test_project_config
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
testCase.TestData.root = fileparts(fileparts(mfilename('fullpath')));
addpath(testCase.TestData.root);
setup_paths();
end

function testMaxJointSpeed(testCase)
cfg = project_config();
verifyEqual(testCase, cfg.c8.maxJointSpeed, deg2rad([331 332 450 450 450 720]'), 'AbsTol', 1e-12);
end

function testJointLimits(testCase)
cfg = project_config();
expected = deg2rad([-240 240; -158 65; -61 202; -200 200; -135 135; -360 360]);
verifyEqual(testCase, cfg.c8.jointLimits, expected, 'AbsTol', 1e-12);
end

function testJointSense(testCase)
cfg = project_config();
verifyEqual(testCase, cfg.c8.jointSense, [1 -1 -1 -1 -1 -1]');
end

function testPainterToolPose(testCase)
% Paint gun TCP measured with robot.PoseTool: (50, 0, 450) mm, rotated 30 deg about y.
cfg = project_config();
verifyEqual(testCase, cfg.robots.painter.toolPose, pose_trans([0.05 0 0.45]) * pose_roty(pi / 6), 'AbsTol', 1e-15);
end

function testStationPaths(testCase)
cfg = project_config();
[~, name, ext] = fileparts(cfg.paths.station);
verifyEqual(testCase, [name ext], 'istasyon.rdk');
verifyEqual(testCase, cfg.station.name, 'istasyon');
verifyTrue(testCase, isfile(cfg.paths.paintGun));
verifyTrue(testCase, isfile(cfg.paths.robotFile));
end

function testJointLimitsInMdhCoordinates(testCase)
cfg = project_config();
expected = deg2rad([-240 240; -65 158; -202 61; -200 200; -135 135; -360 360]);
verifyEqual(testCase, cfg.c8.jointLimitsMdh, expected, 'AbsTol', 1e-12);
end

function testPayload(testCase)
cfg = project_config();
verifyEqual(testCase, cfg.c8.payload, [3 8]);
end

function testResultsPath(testCase)
cfg = project_config();
[~, name] = fileparts(cfg.paths.results);
verifyEqual(testCase, name, 'results');
end

function testSetupPathsFromOtherFolder(testCase)
old = cd(tempdir);
restore = onCleanup(@() cd(old));
root = setup_paths();
verifyEqual(testCase, root, testCase.TestData.root);
end
