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
%     cfg.robots.<r>.base   robot base pose in the cell frame, 4x4, m, for
%                           r = painter (R3), holder (R1), assembler (R2)
%     cfg.robots.holder.toolName/toolPose     R1 gripper name, flange to TCP 4x4 (m)
%     cfg.robots.assembler.toolName/toolPose  R2 gripper name, flange to TCP 4x4 (m)
%     cfg.robots.assembler.driverName/driverPose  R2 screwdriver TCP, 4x4 (m)
%     cfg.paths.conveyor    belt conveyor file from the RoboDK library (char)
%     cfg.paths.motorHousing/motorCap  motor part meshes from make_motor_parts (char)
%     cfg.cell.nMotors      number of motors produced by run_scenario
%     cfg.cell.seed         random seed of the unpainted gap positions
%     cfg.cell.simSpeed     RoboDK simulation speed factor
%     cfg.cell.motor        motor (RS-755 DC motor scaled by 2), m: housing
%                           radius, end cap radius, housing length from the
%                           front face to the open end, end cap length from
%                           the open end to the rear face, depth of the R1
%                           grip from the front face, screw circle radius
%     cfg.cell.workPoint    point of the held motor in front of the camera, 3x1, m
%     cfg.cell.beltHeight   belt surface height, m
%     cfg.cell.conveyorIn/conveyorOut  conveyor frame poses, 4x4, m
%     cfg.cell.beltLane     lane of the parts from the conveyor frame (y), m
%     cfg.cell.pickX/placeX x of the pick and place points on the belts, m
%     cfg.cell.partSpacing  distance between waiting housings, m
%     cfg.cell.capTable     centre (2x1, m), size [x y z] (m), cap spacing (m)
%     cfg.cell.camera       inspection camera pose, 4x4, m (looks along +x)
%     cfg.cell.lamp         warning lamp position [x; y], m
%     cfg.cell.paint        gun standoff (m), gap width (rad), inspection
%                           step (rad), joint speed of the paint sweep (rad/s),
%                           half width of the repainted window (rad)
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
cfg.robots.painter.base = pose_trans([1.15 0.62 0]) * pose_rotz(pi / 2);
cfg.robots.holder.name = 'R1 Holder';
cfg.robots.holder.toolName = 'Holder Gripper';
% Long enough for the 64 mm motor shaft between the fingers.
cfg.robots.holder.toolPose = pose_trans([0 0 0.14]);
% Rotated so that the cable box at the back of the base faces away from the input belt.
cfg.robots.holder.base = pose_rotz(-pi / 2);
cfg.robots.assembler.name = 'R2 Assembler';
cfg.robots.assembler.toolName = 'Assembler Gripper';
cfg.robots.assembler.toolPose = pose_trans([0 0 0.11]);
cfg.robots.assembler.driverName = 'Assembler Screwdriver';
cfg.robots.assembler.driverPose = pose_trans([0.08 0 0.12]);
cfg.robots.assembler.base = pose_trans([0 1.40 0]) * pose_rotz(pi);

cfg.paths.conveyor = fullfile(cfg.root, 'assets', 'robots', 'Conveyor.robot');
cfg.paths.motorHousing = fullfile(cfg.root, 'assets', 'parts', 'motor_housing.stl');
cfg.paths.motorCap = fullfile(cfg.root, 'assets', 'parts', 'motor_cap.stl');
cfg.cell.nMotors = 3;
cfg.cell.seed = 7;
cfg.cell.simSpeed = 3;
cfg.cell.motor = struct('radius', 0.044, 'capRadius', 0.0416, 'length', 0.070, 'cap', 0.0492, 'grip', 0.020, ...
    'screwRadius', 0.034);
cfg.cell.workPoint = [0; 0.62; 0.75];
cfg.cell.beltHeight = 0.3665;
% The conveyor frame lies on one edge of the 0.60 m wide belt (belt surface from
% +0.01 to +0.61 m in frame y, from -0.06 to +2.06 m in frame x).
cfg.cell.conveyorIn = pose_trans([-2.13 -0.84 0]);
cfg.cell.conveyorOut = pose_trans([0.06 -0.84 0]);
cfg.cell.beltLane = 0.44;
cfg.cell.pickX = -0.18;
cfg.cell.placeX = 0.22;
cfg.cell.partSpacing = 0.30;
cfg.cell.capTable = struct('centre', [0.40; 1.65], 'size', [0.40 0.30 0.50], 'spacing', 0.10);
cfg.cell.camera = pose_trans([-0.60 0.62 0.75]);
cfg.cell.lamp = [0.75; 1.20];
cfg.cell.paint = struct('standoff', 0.15, 'gapWidth', deg2rad(50), 'inspectStep', deg2rad(20), 'sweepSpeed', deg2rad(60), ...
    'repaintHalf', deg2rad(35));

cfg.c8.jointLimits = deg2rad([-240 240; -158 65; -61 202; -200 200; -135 135; -360 360]);
cfg.c8.maxJointSpeed = deg2rad([331 332 450 450 450 720]');
cfg.c8.payload = [3 8];
cfg.c8.jointSense = [1 -1 -1 -1 -1 -1]';
cfg.c8.jointLimitsMdh = sort(cfg.c8.jointSense .* cfg.c8.jointLimits, 2);
end
