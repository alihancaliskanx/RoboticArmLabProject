function cfg = project_config()
% PROJECT_CONFIG  Central parameter set of the project.
%   cfg = project_config()
%   Output (struct):
%     cfg.root              repository root folder (char)
%     cfg.paths.results     folder for generated figures and tables (char)
%     cfg.paths.robotFile   Epson C8 robot file from the RoboDK library (char)
%     cfg.c8.jointLimits    joint ranges [lower upper], 6x2, rad
%     cfg.c8.maxJointSpeed  maximum joint speeds, 6x1, rad/s
%     cfg.c8.payload        [rated max] payload, kg
%   Epson C8 values are the C8-A701 column of the Epson "Manipulator manual
%   C8 series Rev.8", section 2.6.1.
cfg.root = fileparts(fileparts(mfilename('fullpath')));

cfg.paths.results = fullfile(cfg.root, 'results');
cfg.paths.robotFile = fullfile(cfg.root, 'assets', 'robots', 'Epson-C8.robot');

cfg.c8.jointLimits = deg2rad([-240 240; -158 65; -61 202; -200 200; -135 135; -360 360]);
cfg.c8.maxJointSpeed = deg2rad([331 332 450 450 450 720]');
cfg.c8.payload = [3 8];
end
