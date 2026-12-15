function cfg = project_config()
% PROJECT_CONFIG  Central parameter set of the project.
%   cfg = project_config()
%   Output (struct):
%     cfg.root              repository root folder (char)
%     cfg.paths.results     folder for generated figures and tables (char)
%     cfg.paths.robotFile   Epson C8 robot file from the RoboDK library (char)
%     cfg.paths.paintGun    paint gun tool file from the RoboDK library (char)
%     cfg.paths.station     saved RoboDK station, istasyon.rdk (char)
%     cfg.station.name      RoboDK station name (char)
%     cfg.robots.painter.name      name of the analysed robot in RoboDK (char)
%     cfg.robots.painter.toolName  name of the paint gun tool in RoboDK (char)
%     cfg.robots.painter.toolPose  flange to paint gun TCP, 4x4, m (measured
%                                  with robot.PoseTool)
%     cfg.c8.jointLimits    joint ranges [lower upper], 6x2, rad (RoboDK/controller)
%     cfg.c8.jointLimitsMdh same ranges in MDH joint coordinates, 6x2, rad
%     cfg.c8.maxJointSpeed  maximum joint speeds, 6x1, rad/s
%     cfg.c8.payload        [rated max] payload, kg
%     cfg.c8.jointSense     6x1 of +1/-1: q_MDH = jointSense .* q_RoboDK
%   Epson C8 values are the C8-A701 column of the Epson "Manipulator manual
%   C8 series Rev.8", section 2.6.1. jointLimits and maxJointSpeed are given
%   in RoboDK/controller joint coordinates. jointSense was measured against
%   RoboDK's Epson C8 model (robot.SolveFK, 200 random configurations).
cfg.root = fileparts(fileparts(mfilename('fullpath')));

cfg.paths.results = fullfile(cfg.root, 'results');
cfg.paths.robotFile = fullfile(cfg.root, 'assets', 'robots', 'Epson-C8.robot');
cfg.paths.paintGun = fullfile(cfg.root, 'assets', 'tools', 'paint_gun.tool');
cfg.paths.station = fullfile(cfg.root, 'istasyon.rdk');

cfg.station.name = 'istasyon';
cfg.robots.painter.name = 'R3 Painter';
cfg.robots.painter.toolName = 'Paint Gun';
cfg.robots.painter.toolPose = pose_trans([0.05 0 0.45]) * pose_roty(pi / 6);

cfg.c8.jointLimits = deg2rad([-240 240; -158 65; -61 202; -200 200; -135 135; -360 360]);
cfg.c8.maxJointSpeed = deg2rad([331 332 450 450 450 720]');
cfg.c8.payload = [3 8];
cfg.c8.jointSense = [1 -1 -1 -1 -1 -1]';
cfg.c8.jointLimitsMdh = sort(cfg.c8.jointSense .* cfg.c8.jointLimits, 2);
end
