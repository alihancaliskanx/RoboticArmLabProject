function tests = test_motor_parts
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_paths();
testCase.TestData.cfg = project_config();
end

function testHousingMatchesConfig(testCase)
% Front face at z = 0, open end at z = length, can radius = radius.
cfg = testCase.TestData.cfg;
P = stlread(cfg.paths.motorHousing).Points / 1000;
verifyEqual(testCase, max(P(:, 3)), cfg.cell.motor.length, 'AbsTol', 5e-4);
verifyEqual(testCase, min(P(:, 3)), -cfg.cell.motor.shaft, 'AbsTol', 5e-4);
verifyEqual(testCase, max(hypot(P(:, 1), P(:, 2))), cfg.cell.motor.radius, 'AbsTol', 5e-4);
end

function testCapMatchesConfig(testCase)
% Rear face at z = 0, seam at z = cap; the terminals stick out behind the rear face.
cfg = testCase.TestData.cfg;
P = stlread(cfg.paths.motorCap).Points / 1000;
verifyEqual(testCase, max(P(:, 3)), cfg.cell.motor.cap, 'AbsTol', 5e-4);
verifyEqual(testCase, min(P(:, 3)), -cfg.cell.motor.rear, 'AbsTol', 5e-4);
verifyEqual(testCase, max(hypot(P(:, 1), P(:, 2))), cfg.cell.motor.capRadius, 'AbsTol', 5e-4);
end

function testScrewHolesOnCapXAxis(testCase)
% Counterbores of radius 3.6 mm in the rear face at x = +-screwRadius, y = 0.
cfg = testCase.TestData.cfg;
P = stlread(cfg.paths.motorCap).Points / 1000;
r = cfg.cell.motor.screwRadius;
for s = [-1 1]
    onRim = abs(hypot(P(:, 1) - s * r, P(:, 2)) - 0.0036) < 1e-4 & P(:, 3) > 0 & P(:, 3) < 0.004;
    verifyGreaterThan(testCase, nnz(onRim), 8, sprintf('screw hole at x = %+.3f m', s * r));
end
end
