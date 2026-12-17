function zipFile = make_submission(zipFile)
% MAKE_SUBMISSION  Pack the assignment into the single zip file that is handed in.
%   zipFile = make_submission(zipFile)
%   Input:
%     zipFile  output path (char); default <repository root>/MKT401_submission.zip
%   Output:
%     zipFile  path of the written zip (char)
%   Contents: rapor.pdf (built from report/rapor.tex) at the top level,
%   istasyon.rdk, the code (the .m files at the root, config/, lib/,
%   analysis/, scenario/, assets/, tests/), README.md and the recordings in
%   video/. Stops with an error if the report, the station, a file required
%   by the assignment or the recordings are missing.
root = fileparts(fileparts(mfilename('fullpath')));
if nargin < 1
    zipFile = fullfile(root, 'MKT401_submission.zip');
end

required = {'istasyon.rdk', 'main.m', 'fk_mdh.m', 'jacobian_analytic.m', 'jacobian_numeric_robodk.m', ...
    'jacobian_numeric_fd.m', 'traj_joint.m', 'traj_cart.m', 'singularity_demo.m', 'run_scenario.m', ...
    'setup_paths.m', 'README.md'};
missing = required(~cellfun(@(f) isfile(fullfile(root, f)), required));
assert(isempty(missing), 'make_submission:missing', 'Missing files: %s', strjoin(missing, ', '));
report = fullfile(root, 'report', 'rapor.pdf');
assert(isfile(report), 'make_submission:report', 'Build report/rapor.pdf first (latexmk -pdf rapor.tex).');
videos = dir(fullfile(root, 'video'));
videos = videos(~[videos.isdir] & ~startsWith({videos.name}, '.'));
assert(~isempty(videos), 'make_submission:video', 'No recordings in video/.');

stage = tempname;
mkdir(stage);
cleanup = onCleanup(@() rmdir(stage, 's'));
rootFiles = dir(fullfile(root, '*.m'));
files = [{rootFiles.name}, {'istasyon.rdk', 'README.md'}];
for k = 1:numel(files)
    copyfile(fullfile(root, files{k}), stage);
end
for folder = {'config', 'lib', 'analysis', 'scenario', 'assets', 'tests', 'video'}
    copyfile(fullfile(root, folder{1}), fullfile(stage, folder{1}));
end
copyfile(report, stage);
gitkeep = dir(fullfile(stage, '**', '.gitkeep'));
for k = 1:numel(gitkeep)
    delete(fullfile(gitkeep(k).folder, gitkeep(k).name));
end

zip(zipFile, '*', stage);
fprintf('Wrote %s (%d recordings)\n', zipFile, numel(videos));
end
