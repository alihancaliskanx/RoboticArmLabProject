function root = setup_paths()
% SETUP_PATHS  Add the project folders to the MATLAB path.
%   root = setup_paths()
%   Output:
%     root  repository root folder (char). Taken from this file's location,
%           so the function works from any current folder.
root = fileparts(mfilename('fullpath'));
folders = {'config', 'lib', 'analysis', 'scenario', 'tools'};
for i = 1:numel(folders)
    addpath(genpath(fullfile(root, folders{i})));
end
end
