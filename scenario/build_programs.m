function build_programs(RDK, st, cfg)
% BUILD_PROGRAMS  Parts, targets and RoboDK programs of the motor cell.
%   build_programs(RDK, st, cfg)
%   Inputs:
%     RDK  Robolink object
%     st   struct from build_station (robots, tools, conveyors, world frame)
%     cfg  struct from project_config
%   Adds the parts (housings on the input belt, caps on the table, hidden
%   screws), one program per robot and conveyor, the station script
%   cell_events and the program Main. Main resets the cell with
%   cell_events(reset) and starts the other programs as parallel threads, so
%   the cell runs from RoboDK alone (right click Main, Run). The programs wait
%   for each other through simulated digital signals, one set per motor k:
%     IN_k         input belt brought housing k to the pick point
%     PICKED_k     R1 lifted housing k off the belt
%     HELD_k       R1 holds housing k at the work point
%     ASSEMBLED_k  R2 fitted the cap and both screws and moved away
%     GUN_k        R3 at the paint pose
%     PAINTED_k    R1 finished the paint sweep
%     REPAINT_k    the camera found the strip, R1 waits for the gun
%     GUN2_k       R3 at the paint pose again
%     REPAINTED_k  R1 finished the repaint
%     PARKED_k     R3 left the work point
%     PLACED_k     R1 put motor k on the output belt
%   All targets are joint targets from front, elbow-up IK solutions, so every
%   run uses the same arm configurations. The data cell_events needs is
%   stored as station parameters in RoboDK units (mm, deg).
rng(cfg.cell.seed);
geomDir = tempname;
mkdir(geomDir);
cleanup = onCleanup(@() rmdir(geomDir, 's'));
mot = cfg.cell.motor;
R = mot.radius;
L = mot.length;
t = mot.cap;
G = mot.grip;
M = cfg.cell.workPoint;
belt = cfg.cell.beltHeight;
yIn = cfg.cell.conveyorIn(2, 4) + cfg.cell.beltLane;
yOut = cfg.cell.conveyorOut(2, 4) + cfg.cell.beltLane;
N = cfg.cell.nMotors;
paint = cfg.cell.paint;
tab = cfg.cell.capTable;
spacing = cfg.cell.partSpacing;
down = [0; 0; -1];
up = @(T, d) pose_trans(d) * T;
r1 = st.holder;
r2 = st.assembler;
r3 = st.painter;
grip1 = cfg.robots.holder.toolPose;
grip2 = cfg.robots.assembler.toolPose;
driver = cfg.robots.assembler.driverPose;
gun = cfg.robots.painter.toolPose;
jointSpeed = 150;

% Poses (m): R1 holds the motor axis along +y with the open end towards R2.
% The camera and the gun aim at the middle of the housing between the R1
% fingers and the cap. The terminals behind the cap keep the finished motor
% from standing on its rear face, so it is laid down on the output belt.
pickPose = pose_from_z([cfg.cell.pickX; yIn; belt + L], down, [0; 1; 0]);
holdPose = pose_from_z(M - [0; (G + L) / 2; 0], [0; 1; 0], [1; 0; 0]);
placePose = pose_from_z([cfg.cell.placeX; yOut + (L + t) / 2; belt + R], [0; -1; 0], [1; 0; 0]);
front = M + [0; (L - G) / 2; 0];
capPose = pose_from_z(front + [0; t; 0], [0; -1; 0], [1; 0; 0]);
screwAt = [front + [mot.screwRadius; t; 0], front + [-mot.screwRadius; t; 0]];
gunPose = pose_from_z(M + [R + paint.standoff; 0; 0], [-1; 0; 0], [0; 1; 0]);
% R3 waits at the park pose and R1 pulls the motor in before it swings: the
% swing to the output belt passes the side of R3.
parkPose = pose_trans([0.40 0 0.20]) * gunPose;
approachPose = up(gunPose, [0.15 0 0]);
retreatPose = pose_from_z([0; 0.30; 0.95], [0; 1; 0], [1; 0; 0]);
onBelt = @(x) pose_trans([x yIn belt + L]) * pose_rotx(pi);
capPos = [tab.centre(1) + ((1:N) - (N + 1) / 2) * tab.spacing; repmat(tab.centre(2), 1, N); repmat(tab.size(3) + t, 1, N)];
% The screwdriver of the dual head points to -x, where the caps already taken stood.
capAt = @(k) pose_from_z(capPos(:, k), down, [-1; 0; 0]);

% Parts. Housings ride on the input belt; screws are children of their housing
% at the pose they get under the screwdriver and stay hidden until then.
stl_shape(fullfile(geomDir, 'screw.stl'), 'cylinder', [5 4]);
robots = {r1, r2, r3};
for i = 1:3
    robots{i}.setJoints(zeros(1, 6));
end
motorAtHold = holdPose / pickPose * onBelt(cfg.cell.pickX);
for k = 1:N
    housing = add_part(RDK, cfg.paths.motorHousing, st.world, sprintf('Motor %d', k), [0.55 0.57 0.6 1]);
    housing.setPoseAbs(pose_si2rdk(onBelt(cfg.cell.pickX - k * spacing)));
    RDK.setParam(sprintf('POSE Motor %d', k), pose_text(housing.PoseAbs()));
    attach_to_belt(housing, st.conveyorIn);
    cap = add_part(RDK, cfg.paths.motorCap, st.world, sprintf('Cap %d', k), [0.2 0.2 0.22 1]);
    cap.setPoseAbs(pose_si2rdk(pose_from_z(capPos(:, k), down, [1; 0; 0])));
    RDK.setParam(sprintf('POSE Cap %d', k), pose_text(cap.PoseAbs()));
    for s = 1:2
        screw = add_part(RDK, fullfile(geomDir, 'screw.stl'), housing, sprintf('Screw %d.%d', k, s), [0.75 0.75 0.78 1]);
        screw.setPose(pose_si2rdk(motorAtHold \ pose_from_z(screwAt(:, s), [0; 1; 0], [1; 0; 0])));
        screw.setVisible(0);
    end
end

% Targets (joint targets, deg).
frames = cellfun(@(name) RDK.AddFrame(name, st.world), {'R1 Targets', 'R2 Targets', 'R3 Targets', 'Conveyor Targets'}, ...
    'UniformOutput', false);
q.pickAbove = ik(r1, up(pickPose, [0 0 0.15]), grip1, zeros(1, 6));
q.pick = ik(r1, pickPose, grip1, q.pickAbove);
q.hold = ik(r1, holdPose, grip1, q.pickAbove);
q.retreat = ik(r1, retreatPose, grip1, q.hold);
q.placeAbove = ik(r1, up(placePose, [0 0 0.15]), grip1, q.retreat);
q.place = ik(r1, placePose, grip1, q.placeAbove);
% Joint 6 turns away from its nearer limit so that a full turn fits.
dirJ6 = 1 - 2 * (q.hold(6) > 0);
tg = @(f, robot, name, joints) joint_target(RDK, frames{f}, robot, name, joints);
T1 = struct('pickAbove', tg(1, r1, 'R1 Pick Above', q.pickAbove), 'pick', tg(1, r1, 'R1 Pick', q.pick), ...
    'hold', tg(1, r1, 'R1 Hold', q.hold), 'retreat', tg(1, r1, 'R1 Retreat', q.retreat), ...
    'placeAbove', tg(1, r1, 'R1 Place Above', q.placeAbove), 'place', tg(1, r1, 'R1 Place', q.place), ...
    'sweepEnd', tg(1, r1, 'R1 Sweep End', q.hold + [0 0 0 0 0 360 * dirJ6]), 'home', tg(1, r1, 'R1 Home', zeros(1, 6)));

q.capPre = ik(r2, up(capPose, [0 0.12 0]), grip2, zeros(1, 6));
q.capInsert = ik(r2, capPose, grip2, q.capPre);
q.capBack = ik(r2, up(capPose, [0 0.10 0]), grip2, q.capInsert);
T2 = struct('capPre', tg(2, r2, 'R2 Cap Pre', q.capPre), 'capInsert', tg(2, r2, 'R2 Cap Insert', q.capInsert), ...
    'capBack', tg(2, r2, 'R2 Cap Back', q.capBack), 'home', tg(2, r2, 'R2 Home', zeros(1, 6)));
capAbove = cell(1, N);
capTake = cell(1, N);
for k = 1:N
    qa = ik(r2, up(capAt(k), [0 0 0.12]), grip2, zeros(1, 6));
    capAbove{k} = tg(2, r2, sprintf('R2 Cap %d Above', k), qa);
    capTake{k} = tg(2, r2, sprintf('R2 Cap %d', k), ik(r2, capAt(k), grip2, qa));
end
screwAbove = cell(1, 2);
screwOn = cell(1, 2);
for s = 1:2
    T = pose_from_z(screwAt(:, s), [0; -1; 0], [1; 0; 0]);
    qa = ik(r2, up(T, [0 0.06 0]), driver, q.capBack);
    screwAbove{s} = tg(2, r2, sprintf('R2 Screw %d Above', s), qa);
    % The 4 mm screw head stands on the cap; the bit stops 1 mm above it.
    screwOn{s} = tg(2, r2, sprintf('R2 Screw %d', s), ik(r2, up(T, [0 0.005 0]), driver, qa));
end

q.park = ik(r3, parkPose, gun, zeros(1, 6));
q.approach = ik(r3, approachPose, gun, q.park);
q.gun = ik(r3, gunPose, gun, q.approach);
T3 = struct('park', tg(3, r3, 'R3 Park', q.park), 'approach', tg(3, r3, 'R3 Approach', q.approach), ...
    'gun', tg(3, r3, 'R3 Paint', q.gun));

% Programs.
call = @(p, varargin) p.RunInstruction(['cell_events(' strjoin(varargin, ', ') ')'], RDK.INSTRUCTION_CALL_PROGRAM);
signal = @(p, name, k) p.setDO(sprintf('%s_%d', name, k), '1');
await = @(p, name, k) p.waitDI(sprintf('%s_%d', name, k), '1', -1);
num = @(k) sprintf('%d', k);
gapStart = rand(1, N) * (360 - rad2deg(paint.gapWidth));

p1 = RDK.AddProgram('R1_Holder', r1);
p1.setPoseTool(st.holderTool);
p1.setSpeed(500, jointSpeed);
for k = 1:N
    await(p1, 'IN', k);
    p1.addMoveJ(T1.pickAbove);
    p1.addMoveL(T1.pick);
    call(p1, 'grab', num(k));
    signal(p1, 'PICKED', k);
    p1.addMoveL(T1.pickAbove);
    p1.addMoveJ(T1.hold);
    signal(p1, 'HELD', k);
    await(p1, 'ASSEMBLED', k);
    await(p1, 'GUN', k);
    p1.setSpeed(-1, rad2deg(paint.sweepSpeed));
    call(p1, 'paint_start', num(k));
    p1.addMoveJ(tg(1, r1, sprintf('R1 Gap Start %d', k), q.hold + [0 0 0 0 0 gapStart(k) * dirJ6]));
    call(p1, 'spray_off');
    p1.addMoveJ(tg(1, r1, sprintf('R1 Gap End %d', k), q.hold + [0 0 0 0 0 (gapStart(k) + rad2deg(paint.gapWidth)) * dirJ6]));
    call(p1, 'spray_on');
    p1.addMoveJ(T1.sweepEnd);
    call(p1, 'paint_end');
    p1.setSpeed(-1, jointSpeed);
    signal(p1, 'PAINTED', k);
    p1.addMoveJ(T1.hold);
    call(p1, 'inspect', num(k));
    signal(p1, 'REPAINT', k);
    await(p1, 'GUN2', k);
    call(p1, 'repaint', num(k));
    signal(p1, 'REPAINTED', k);
    await(p1, 'PARKED', k);
    p1.addMoveJ(T1.retreat);
    p1.addMoveJ(T1.placeAbove);
    p1.addMoveL(T1.place);
    call(p1, 'release', num(k));
    signal(p1, 'PLACED', k);
    p1.addMoveL(T1.placeAbove);
end
p1.addMoveJ(T1.home);

p2 = RDK.AddProgram('R2_Assembler', r2);
p2.setPoseTool(st.assemblerTool);
p2.setSpeed(500, jointSpeed);
fetch_cap(1);
for k = 1:N
    await(p2, 'HELD', k);
    p2.addMoveL(T2.capInsert);
    call(p2, 'fit_cap', num(k));
    p2.addMoveL(T2.capBack);
    p2.setPoseTool(st.driverTool);
    for s = 1:2
        p2.addMoveJ(screwAbove{s});
        call(p2, 'screw', num(k), num(s));
        p2.addMoveL(screwOn{s});
        p2.addMoveL(screwAbove{s});
    end
    p2.setPoseTool(st.assemblerTool);
    p2.addMoveJ(T2.home);
    signal(p2, 'ASSEMBLED', k);
    if k < N
        fetch_cap(k + 1);
    end
end

p3 = RDK.AddProgram('R3_Painter', r3);
p3.setPoseTool(st.tool);
p3.setSpeed(400, 120);
p3.addMoveJ(T3.park);
for k = 1:N
    await(p3, 'HELD', k);
    p3.addMoveJ(T3.approach);
    await(p3, 'ASSEMBLED', k);
    p3.addMoveL(T3.gun);
    signal(p3, 'GUN', k);
    await(p3, 'PAINTED', k);
    p3.addMoveL(T3.approach);
    await(p3, 'REPAINT', k);
    p3.addMoveL(T3.gun);
    signal(p3, 'GUN2', k);
    await(p3, 'REPAINTED', k);
    p3.addMoveL(T3.approach);
    p3.addMoveJ(T3.park);
    signal(p3, 'PARKED', k);
end

beltSpeed = 250;
convIn0 = st.conveyorIn.Joints();
convOut0 = st.conveyorOut.Joints();
pIn = RDK.AddProgram('Conveyor_In', st.conveyorIn);
pIn.setSpeed(beltSpeed, beltSpeed);
pOut = RDK.AddProgram('Conveyor_Out', st.conveyorOut);
pOut.setSpeed(beltSpeed, beltSpeed);
for k = 1:N
    pIn.addMoveJ(tg(4, st.conveyorIn, sprintf('Conveyor In %d', k), convIn0 + k * spacing * 1000));
    signal(pIn, 'IN', k);
    await(pIn, 'PICKED', k);
    await(pOut, 'PLACED', k);
    pOut.addMoveJ(tg(4, st.conveyorOut, sprintf('Conveyor Out %d', k), convOut0 + k * spacing * 1000));
end
signal(pOut, 'DONE', 1);

events = RDK.AddFile(fullfile(cfg.root, 'scenario', 'cell_events.py'));
events.setName('cell_events');
main = RDK.AddProgram('Main');
call(main, 'reset');
for name = {'Conveyor_In', 'Conveyor_Out', 'R1_Holder', 'R2_Assembler', 'R3_Painter'}
    main.RunInstruction(name{1}, RDK.INSTRUCTION_START_THREAD);
end

% Data for cell_events (mm, deg) and the gap centres for the report (rad).
names = {'IN', 'PICKED', 'HELD', 'ASSEMBLED', 'GUN', 'PAINTED', 'REPAINT', 'GUN2', 'REPAINTED', 'PARKED', 'PLACED'};
[kk, nn] = ndgrid(1:N, 1:numel(names));
signals = [arrayfun(@(i) sprintf('%s_%d', names{nn(i)}, kk(i)), 1:numel(kk), 'UniformOutput', false), {'DONE_1'}];
D = (R + paint.standoff) * 1000;
volume = [0 0 0, 4 0 0, 0 1 0, 1 0 0 1; 0 0 D, (L - G) * 500 + 5, 0, D, 0, 6, D, 1 0 0 1];
params = {'N_MOTORS', N; 'SIM_SPEED', cfg.cell.simSpeed; 'SIGNALS', strjoin(signals, ' ');
    'HOME R1 Holder', zeros(1, 6); 'HOME R2 Assembler', zeros(1, 6); 'HOME R3 Painter', zeros(1, 6);
    'HOME Conveyor In', convIn0; 'HOME Conveyor Out', convOut0;
    'HOLD_J', q.hold; 'DIR_J6', dirJ6; 'J6_LIMITS', rad2deg(cfg.c8.jointLimits(6, :));
    'INSPECT_STEP_DEG', rad2deg(paint.inspectStep); 'REPAINT_HALF_DEG', rad2deg(paint.repaintHalf);
    'SWEEP_SPEED_DEG', rad2deg(paint.sweepSpeed); 'JOINT_SPEED_DEG', jointSpeed;
    'SPRAY_PARAMS', 'ELLYPSE PROJECT PARTICLE=SPHERE(3,6) STEP=8x8 RAND=1'; 'SPRAY_VOLUME', reshape(volume', 1, [])};
for i = 1:size(params, 1)
    value = params{i, 2};
    if isnumeric(value)
        value = sprintf('%.6f ', value);
    end
    RDK.setParam(params{i, 1}, strtrim(value));
end
for k = 1:N
    RDK.setParam(sprintf('GAP_%d', k), sprintf('%.6f', deg2rad(gapStart(k)) + paint.gapWidth / 2));
end

    function fetch_cap(k)
        p2.addMoveJ(capAbove{k});
        p2.addMoveL(capTake{k});
        call(p2, 'take_cap', num(k));
        p2.addMoveL(capAbove{k});
        p2.addMoveJ(T2.capPre);
    end
end

function q = ik(robot, T, T_tool, seed)
% IK  Front, elbow-up IK solution closest to seed (deg); T TCP pose (4x4, m, cell frame).
%   With a pose target RoboDK chose rear, over-the-head solutions that fold the
%   tool into the forearm, so the configuration is chosen here.
flange = pose_rdk2si(robot.PoseAbs()) \ T / T_tool;
sols = robot.SolveIK_All(pose_si2rdk(flange));
assert(~isempty(sols), 'build_programs:unreachable', '%s cannot reach a target.', robot.Name());
sols = sols(1:6, :)';
[arms, ~, idx] = unique(round(sols(:, 2:3), 3), 'rows');
front = false(size(arms, 1), 1);
for a = 1:size(arms, 1)
    c = robot.JointsConfig(sols(find(idx == a, 1), :));
    front(a) = ~any(c(1:2));
end
[~, i] = min(sum(abs(sols - seed), 2) + 1e4 * ~front(idx));
q = sols(i, :);
end

function target = joint_target(RDK, frame, robot, name, joints)
% JOINT_TARGET  Named joint target (joints in deg) of robot under frame.
target = RDK.AddTarget(name, frame, robot);
target.setAsJointTarget();
target.setJoints(joints);
end

function item = add_part(RDK, file, parent, name, color)
% ADD_PART  Object from an STL file under parent, named and coloured.
item = RDK.AddFile(file, parent);
item.setName(name);
item.setColor(color);
end

function attach_to_belt(part, belt)
% ATTACH_TO_BELT  Attach part to the carriage of a conveyor mechanism, keeping its pose.
%   setParentStatic keeps the pose relative to the conveyor base, so the part
%   would jump by the carriage offset.
carriage = belt.PoseAbs() * belt.Pose();
pose = part.PoseAbs();
part.setParent(belt);
part.setPose(carriage \ pose);
end

function text = pose_text(pose)
% POSE_TEXT  4x4 pose (mm) as 16 numbers, row by row.
text = strtrim(sprintf('%.6f ', pose'));
end
