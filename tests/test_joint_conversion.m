function tests = test_joint_conversion
tests = functiontests(localfunctions);
end

function setupOnce(~)
addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_paths();
end

function testRdk2Mdh(testCase)
q = joints_rdk2mdh([90 30 -45 10 -20 180], [1 -1 -1 -1 -1 -1]);
verifyEqual(testCase, q, [pi / 2; -pi / 6; pi / 4; -pi / 18; pi / 9; -pi], 'AbsTol', 1e-12);
end

function testRoundTrip(testCase)
sense = [1 -1 -1 -1 -1 -1]';
j = [12.5 -100 150 -199 134 -359];
verifyEqual(testCase, joints_mdh2rdk(joints_rdk2mdh(j, sense), sense), j, 'AbsTol', 1e-12);
end

function testOutputShapes(testCase)
sense = ones(6, 1);
verifySize(testCase, joints_rdk2mdh(zeros(1, 6), sense), [6 1]);
verifySize(testCase, joints_mdh2rdk(zeros(6, 1), sense), [1 6]);
end
