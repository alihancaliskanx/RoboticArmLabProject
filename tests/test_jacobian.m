function tests = test_jacobian
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_paths();
cfg = project_config();
testCase.TestData.MDH = epson_c8_mdh();
testCase.TestData.T_tool = cfg.robots.painter.toolPose;
end

function testGeometricPlanar2R(testCase)
L1 = 0.5;
L2 = 0.3;
q = [0.4; -1.1];
J = jacobian_geometric(q, [0 0 0 0; 0 L1 0 0], pose_trans([L2 0 0]), 'RR');
s1 = sin(q(1)); c1 = cos(q(1));
s12 = sin(q(1) + q(2)); c12 = cos(q(1) + q(2));
expected = [-L1 * s1 - L2 * s12, -L2 * s12;
             L1 * c1 + L2 * c12,  L2 * c12;
             0, 0; 0, 0; 0, 0; 1, 1];
verifyEqual(testCase, J, expected, 'AbsTol', 1e-12);
end

function testGeometricPrismaticColumn(testCase)
J = jacobian_geometric([0.05; 0.3], [0 0 0.1 0; 0 0.2 0 0], eye(4), 'PR');
verifyEqual(testCase, J(:, 1), [0; 0; 1; 0; 0; 0], 'AbsTol', 1e-12);
end

function testGeometricMatchesFkDerivative(testCase)
MDH = testCase.TestData.MDH;
T_tool = testCase.TestData.T_tool;
rng(5);
h = 1e-6;
for k = 1:10
    q = (rand(6, 1) - 0.5) * 4;
    qd = rand(6, 1) - 0.5;
    Tp = fk_mdh(q + h * qd, MDH, T_tool);
    Tm = fk_mdh(q - h * qd, MDH, T_tool);
    v = (Tp(1:3, 4) - Tm(1:3, 4)) / (2 * h);
    dR = Tp(1:3, 1:3) * Tm(1:3, 1:3)';
    w = [dR(3, 2) - dR(2, 3); dR(1, 3) - dR(3, 1); dR(2, 1) - dR(1, 2)] / 2 / (2 * h);
    J = jacobian_geometric(q, MDH, T_tool);
    verifyEqual(testCase, J * qd, [v; w], 'AbsTol', 1e-6);
end
end

function testGeometricFiniteAtWristSingularity(testCase)
q = [0.3; -0.5; 0.8; 0.2; 0; -0.4];
J = jacobian_geometric(q, testCase.TestData.MDH, testCase.TestData.T_tool);
verifyTrue(testCase, all(isfinite(J(:))));
verifyEqual(testCase, rank(J, 1e-9), 5);
end

function testAnalyticMatchesGeometric(testCase)
rng(6);
for k = 1:20
    q = (rand(6, 1) - 0.5) * 2 * pi;
    verifyEqual(testCase, jacobian_analytic(q), ...
        jacobian_geometric(q, testCase.TestData.MDH, testCase.TestData.T_tool), 'AbsTol', 1e-12);
end
end

function testAnalyticAcceptsRowVector(testCase)
q = [0.1 -0.2 0.3 -0.4 0.5 -0.6];
verifyEqual(testCase, jacobian_analytic(q), jacobian_analytic(q'), 'AbsTol', 1e-15);
end

function testFdSchemeValidated(testCase)
verifyError(testCase, @() jacobian_numeric_fd(zeros(6, 1), testCase.TestData.MDH, testCase.TestData.T_tool, 1e-6, 'backward'), ...
    'MATLAB:unrecognizedStringChoice');
end

function testFdPlanar2R(testCase)
MDH = [0 0 0 0; 0 0.5 0 0];
T_tool = pose_trans([0.3 0 0]);
q = [0.4; -1.1];
Jg = jacobian_geometric(q, MDH, T_tool, 'RR');
verifyEqual(testCase, jacobian_numeric_fd(q, MDH, T_tool, 1e-6, 'forward'), Jg, 'AbsTol', 1e-5);
verifyEqual(testCase, jacobian_numeric_fd(q, MDH, T_tool, 1e-5, 'central'), Jg, 'AbsTol', 1e-9);
end

function testFdEpson(testCase)
rng(7);
q = (rand(6, 1) - 0.5) * 4;
Jg = jacobian_geometric(q, testCase.TestData.MDH, testCase.TestData.T_tool);
verifyEqual(testCase, jacobian_numeric_fd(q, testCase.TestData.MDH, testCase.TestData.T_tool), Jg, 'AbsTol', 1e-5);
end
