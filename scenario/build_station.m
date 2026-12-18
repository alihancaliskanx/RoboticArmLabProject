function station = build_station(RDK, cfg)
% BUILD_STATION  Build the motor cell with its programs in RoboDK and save it as istasyon.rdk.
%   station = build_station(RDK, cfg)
%   Inputs:
%     RDK  Robolink object
%     cfg  struct from project_config
%   Output (struct of RoboDK items):
%     world                       reference frame of the cell
%     holder, assembler, painter  the three Epson C8 robots (R1, R2, R3)
%     holderTool                  R1 gripper (TCP between the fingers)
%     vacuumTool                  R1 suction cup for the box lids
%     assemblerTool, driverTool   R2 dual head: gripper and screwdriver TCPs
%     tool                        R3 paint gun (also station.tool for Part 2)
%     robot                       R3, the robot analysed in Part 2
%     conveyorIn, conveyorAssembler  belt conveyors for the housings and the caps
%                                 (1-axis mechanisms that carry the parts)
%     lamp                        warning lamp head, grey when off
%     camera                      fixed 2D camera looking at the work point along +x
%   Every robot uses the world frame as reference and its end effector as
%   active tool. The parts and the programs come from build_programs; the
%   cell then runs in RoboDK with the program Main. Geometry of the generated
%   parts is written to a temporary folder; RoboDK keeps it inside the station
%   file. Any open station with the same name is closed first.
rdk_check_path({cfg.paths.station, cfg.paths.robotFile, cfg.paths.paintGun, cfg.paths.conveyor, ...
    cfg.paths.motorHousing, cfg.paths.motorCap});
rdk_close_stations(RDK, cfg.station.name);
RDK.AddStation(cfg.station.name);
geomDir = tempname;
mkdir(geomDir);
cleanup = onCleanup(@() rmdir(geomDir, 's'));

world = RDK.AddFrame('Cell');
add_object(RDK, geomDir, world, 'Floor', 'box', [4800 3200 10], pose_trans([0 0.3 -0.012]), [0.75 0.75 0.72 1]);

station.world = world;
station.holder = add_robot(RDK, cfg, world, cfg.robots.holder);
station.assembler = add_robot(RDK, cfg, world, cfg.robots.assembler);
station.painter = add_robot(RDK, cfg, world, cfg.robots.painter);

gun = RDK.AddFile(cfg.paths.paintGun, station.painter);
gun.setName(cfg.robots.painter.toolName);
station.tool = gun;

rMotor = cfg.cell.motor.radius * 1000;
rCap = cfg.cell.motor.capRadius * 1000;
grip = station.holder.AddTool(pose_si2rdk(cfg.robots.holder.toolPose), cfg.robots.holder.toolName);
add_geometry(RDK, geomDir, grip, 'box', [80 80 60], pose_trans([0 0 0.002]), [0.25 0.25 0.28 1]);
fingerLength = (cfg.robots.holder.toolPose(3, 4) + cfg.cell.motor.grip - 0.05) * 1000;
for s = [-1 1]
    add_geometry(RDK, geomDir, grip, 'box', [14 20 fingerLength], pose_trans([s * (rMotor + 9) / 1000 0 0.05]), [0.85 0.65 0.1 1]);
end
station.holderTool = grip;
vac = station.holder.AddTool(pose_si2rdk(cfg.robots.holder.vacuumPose), cfg.robots.holder.vacuumName);
add_geometry(RDK, geomDir, vac, 'box', [40 30 30], pose_trans([0 0.055 0.017]), [0.25 0.25 0.28 1]);
add_geometry(RDK, geomDir, vac, 'cylinder', [18 10], pose_trans([0 0.06 0.032]) * pose_rotx(-pi / 2), [0.15 0.35 0.75 1]);
station.vacuumTool = vac;

grip = station.assembler.AddTool(pose_si2rdk(cfg.robots.assembler.toolPose), cfg.robots.assembler.toolName);
add_geometry(RDK, geomDir, grip, 'box', [70 60 70], pose_trans([0 0 0.002]), [0.25 0.25 0.28 1]);
add_geometry(RDK, geomDir, grip, 'box', [36 2 * rMotor + 36 15], pose_trans([0 0 0.055]), [0.25 0.25 0.28 1]);
for s = [-1 1]
    add_geometry(RDK, geomDir, grip, 'box', [36 12 50], pose_trans([0 s * (rCap + 8) / 1000 0.07]), [0.85 0.65 0.1 1]);
end
d = cfg.robots.assembler.driverPose(1:3, 4) * 1000;
add_geometry(RDK, geomDir, grip, 'box', [d(1) + 30 40 30], pose_trans([d(1) / 2000 0 0.02]), [0.25 0.25 0.28 1]);
add_geometry(RDK, geomDir, grip, 'cylinder', [18 70], pose_trans([d(1) / 1000 0 0.03]), [0.15 0.35 0.75 1]);
add_geometry(RDK, geomDir, grip, 'cylinder', [3 d(3) - 100], pose_trans([d(1) / 1000 0 0.10]), [0.8 0.8 0.8 1]);
station.assemblerTool = grip;
station.driverTool = station.assembler.AddTool(pose_si2rdk(cfg.robots.assembler.driverPose), cfg.robots.assembler.driverName);
station.assembler.setPoseTool(grip);
station.holder.setPoseTool(station.holderTool);
station.painter.setPoseTool(gun);

station.conveyorIn = add_conveyor(RDK, cfg, world, 'Conveyor In', cfg.cell.conveyorIn);
station.conveyorAssembler = add_conveyor(RDK, cfg, world, 'Conveyor Assembler', cfg.cell.conveyorAssembler);

% Pallet from boards and blocks (mm): bottom boards, 3 x 3 blocks, stringers,
% top deck. The boxes for the finished motors stand on it.
p = cfg.cell.pallet;
s = p.size * 1000;
[bx, by] = meshgrid([-1 0 1] * (s(1) / 2 - 50), [-1 0 1] * (s(2) / 2 - 50));
rails = [-1 0 1]' * (s(2) / 2 - 50);
deck = linspace(-1, 1, 5)' * (s(2) / 2 - 30);
x0 = -s(1) / 2;
x1 = s(1) / 2;
boards = [repmat(x0, 3, 1), rails - 50, zeros(3, 1), repmat(x1, 3, 1), rails + 50, repmat(22, 3, 1);
    bx(:) - 50, by(:) - 50, repmat(22, 9, 1), bx(:) + 50, by(:) + 50, repmat(s(3) - 44, 9, 1);
    repmat(x0, 3, 1), rails - 50, repmat(s(3) - 44, 3, 1), repmat(x1, 3, 1), rails + 50, repmat(s(3) - 22, 3, 1);
    repmat(x0, 5, 1), deck - 30, repmat(s(3) - 22, 5, 1), repmat(x1, 5, 1), deck + 30, repmat(s(3), 5, 1)];
add_object(RDK, geomDir, world, 'Pallet', 'cuboids', boards, pose_trans([p.centre; 0]), [0.76 0.6 0.42 1]);
lid = cfg.cell.lid;
add_object(RDK, geomDir, world, 'Lid Stand', 'box', [lid.size(1:2) + 0.03, lid.standHeight] * 1000, ...
    pose_trans([lid.stand; 0]), [0.3 0.3 0.3 1]);

lampBase = [cfg.cell.lamp; 0];
add_object(RDK, geomDir, world, 'Lamp Pole', 'box', [40 40 1300], pose_trans(lampBase), [0.3 0.3 0.3 1]);
station.lamp = add_object(RDK, geomDir, world, 'Warning Lamp', 'cylinder', [55 110], pose_trans(lampBase + [0; 0; 1.3]), [0.5 0.5 0.5 1]);

camFrame = RDK.AddFrame('Inspection Camera', world);
camFrame.setPose(pose_si2rdk(pose_from_z(cfg.cell.camera(1:3, 4), [1; 0; 0], [0; -1; 0])));
add_object(RDK, geomDir, camFrame, 'Camera Body', 'box', [60 60 90], pose_trans([0 0 -0.09]), [0.1 0.1 0.1 1]);
add_object(RDK, geomDir, world, 'Camera Stand', 'box', [40 40 cfg.cell.camera(3, 4) * 1000 - 30], ...
    pose_trans([cfg.cell.camera(1:2, 4); 0] - [0.09; 0; 0]), [0.3 0.3 0.3 1]);
% Docked: a separate camera window gets tiled next to RoboDK by tiling window
% managers, and the station tree does not come back after RoboDK shrinks.
station.camera = RDK.Cam2D_Add(camFrame, 'FOCAL_LENGTH=6 FOV=24 FAR_LENGTH=3000 SIZE=640x480 BG_COLOR=black DOCKED');
station.camera.setName('Inspection Camera View');
station.camera.setParam('Open', '0');

station.robot = station.painter;
build_programs(RDK, station, cfg);
% Only the equipment is shown: robot flanges, frame axes, tool and camera frames
% and targets are hidden.
for robot = RDK.ItemList(RDK.ITEM_TYPE_ROBOT)
    robot{1}.setVisible(1, RDK.VISIBLE_ROBOT_DEFAULT - RDK.VISIBLE_ROBOT_FLANGE);
end
for item = [RDK.ItemList(RDK.ITEM_TYPE_FRAME), RDK.ItemList(RDK.ITEM_TYPE_TOOL), RDK.ItemList(RDK.ITEM_TYPE_CAMERA)]
    item{1}.setVisible(1, 0);
end
for target = RDK.ItemList(RDK.ITEM_TYPE_TARGET)
    target{1}.setVisible(0);
end
RDK.Save(cfg.paths.station);
end

function robot = add_robot(RDK, cfg, world, spec)
% ADD_ROBOT  Epson C8 on a placement frame; RoboDK offsets new robots, so the base is reset.
%   Inputs: RDK; cfg; world frame item; spec with name and base (4x4, m)
%   Output: robot item, reference frame = world
frame = RDK.AddFrame([spec.name ' Base'], world);
frame.setPose(pose_si2rdk(spec.base));
robot = RDK.AddFile(cfg.paths.robotFile, frame);
robot.setName(spec.name);
robot.Parent().setPose(eye(4));
robot.Parent().setName([spec.name ' Mount']);
robot.setPoseFrame(world);
end

function conveyor = add_conveyor(RDK, cfg, world, name, pose)
% ADD_CONVEYOR  Library belt conveyor placed by its base pose (4x4, m).
frame = RDK.AddFrame([name ' Frame'], world);
frame.setPose(pose_si2rdk(pose));
conveyor = RDK.AddFile(cfg.paths.conveyor, frame);
conveyor.setName(name);
conveyor.Parent().setPose(eye(4));
end

function item = add_object(RDK, geomDir, parent, name, shape, dims, pose, color)
% ADD_OBJECT  Solid from stl_shape (dims in mm) placed at pose (4x4, m) under parent
%   (station root when parent is empty).
fileName = fullfile(geomDir, [matlab.lang.makeValidName(name) '.stl']);
stl_shape(fileName, shape, dims);
if isempty(parent)
    item = RDK.AddFile(fileName);
else
    item = RDK.AddFile(fileName, parent);
end
item.setName(name);
item.setPose(pose_si2rdk(pose));
item.setColor(color);
end

function add_geometry(RDK, geomDir, tool, shape, dims, pose, color)
% ADD_GEOMETRY  Merge a solid (dims in mm, pose 4x4 in m from the flange) into a tool.
item = add_object(RDK, geomDir, [], 'tool shape', shape, dims, eye(4), color);
tool.AddGeometry(item, pose_si2rdk(pose));
item.Delete();
end
