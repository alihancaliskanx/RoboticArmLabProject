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
