function tests = test_rdk_check_path
tests = functiontests(localfunctions);
end

function setupOnce(~)
addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_paths();
end

function testAsciiPathsAccepted(testCase)
verifyWarningFree(testCase, @() rdk_check_path({'/home/user/project/istasyon.rdk', 'C:\Users\ali\a.robot'}));
end

function testTurkishCharactersRejected(testCase)
verifyError(testCase, @() rdk_check_path({fullfile('Masaüstü', 'istasyon.rdk')}), 'rdk_check_path:nonAscii');
verifyError(testCase, @() rdk_check_path({fullfile('Çağlar', 'a.tool')}), 'rdk_check_path:nonAscii');
end
