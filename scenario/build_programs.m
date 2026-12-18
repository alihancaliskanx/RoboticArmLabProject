function build_programs(RDK, st, cfg)
% BUILD_PROGRAMS  Parts, targets and RoboDK programs of the motor cell.
%   build_programs(RDK, st, cfg)
%   Inputs:
%     RDK  Robolink object
%     st   struct from build_station (robots, tools, conveyors, world frame)
%     cfg  struct from project_config
%   Adds the parts (housings on the input belt, caps on the assembler belt, hidden
%   screws, boxes on the pallet, lids on their stand), one program per robot and conveyor, the station script
%   cell_events, the program Main and the Python items Stop, Resume and Reset.
%   Main resets the cell with
%   cell_events(reset) and starts the other programs as parallel threads, so
%   the cell runs from RoboDK alone (right click Main, Run). The programs wait
%   for each other through simulated digital signals, one set per motor k:
%     IN_k         input belt brought housing k to the pick point
%     PICKED_k     R1 lifted housing k off the belt
%     CAP_IN_k     assembler belt brought cap k to the R2 pick point
%     CAP_PICKED_k R2 lifted cap k off the belt
%     HELD_k       R1 holds housing k at the work point
%     ASSEMBLED_k  R2 fitted the cap and both screws and moved away
%     GUN_k        R3 at the paint pose
%     PAINTED_k    R1 finished the paint sweep
%     REPAINT_k    the camera found the strip, R1 waits for the gun
%     GUN2_k       R3 at the paint pose again
%     REPAINTED_k  R1 finished the repaint
%     PARKED_k     R3 left the work point
%     HANDOVER_k   R1 brought motor k to the handover point
%     TAKEN_k      R2 holds motor k by its cap and pulled it out of the R1 fingers
%     REGRIPPED_k  R1 holds motor k again, from above
%     RELEASED_k   R2 let go of motor k and moved away
%     PLACED_k     R1 put motor k into box k on the pallet
%     DONE_1       R1 packed the last motor and went home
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
yCap = cfg.cell.conveyorAssembler(2, 4) + cfg.cell.beltLane;
N = cfg.cell.nMotors;
paint = cfg.cell.paint;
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
home1 = rad2deg(cfg.robots.holder.home);
home2 = rad2deg(cfg.robots.assembler.home);
home3 = rad2deg(cfg.robots.painter.home);
vac = cfg.robots.holder.vacuumPose;
jointSpeed = 150;

% Poses (m): R1 holds the motor axis along +y with the open end towards R2.
% The camera and the gun aim at the middle of the housing between the R1
% fingers and the cap. After the repaint R1 brings the motor down to the
% handover point. R2 takes it by the cap and pulls it 50 mm out of the R1
% fingers along its axis (backing R1 off instead runs into the J3 limit), R1
% grips it again from above on the unpainted front band and lays it flat into
% its box, cap towards R1.
box = cfg.cell.box;
pallet = cfg.cell.pallet;
boxAt = @(k) [pallet.centre + pallet.slots(:, k); pallet.size(3)];
pickPose = pose_from_z([cfg.cell.pickX; yIn; belt + L], down, [0; 1; 0]);
zc = (G + L) / 2;
holdPose = pose_from_z(M - [0; zc; 0], [0; 1; 0], [1; 0; 0]);
hand = cfg.cell.handover;
handPose = pose_from_z(hand - [0; zc; 0], [0; 1; 0], [1; 0; 0]);
pull = [0 0.05 0];
sidePose = pose_from_z(hand - [0; zc - mot.sideGrip; 0] + pull', down, [1; 0; 0]);
rearPose = pose_from_z(hand + [0; L + t - zc; 0], [0; -1; 0], [1; 0; 0]);
mid = (L + t + mot.rear - mot.shaft) / 2;
placeAt = @(k) pose_from_z(boxAt(k) + [mid - mot.sideGrip; 0; box.floor + R], down, [0; 1; 0]);
% Lids: lid 1 lies on top of the stack. The suction cup points down; the gripper
% fingers, horizontal then, point along +x. The cup keeps this turn at the stand
% and at the box, so the lid stays square to the box.
lid = cfg.cell.lid;
lidStackAt = @(k) [lid.stand; lid.standHeight + (N - k) * lid.size(3)];
lidOnBox = @(k) boxAt(k) + [0; 0; box.size(3)];
cupAt = @(p) pose_from_z(p, down, [0; -1; 0]);
front = M + [0; L - zc; 0];
capPose = pose_from_z(front + [0; t; 0], [0; -1; 0], [1; 0; 0]);
screwAt = [front + [mot.screwRadius; t; 0], front + [-mot.screwRadius; t; 0]];
gunPose = pose_from_z(M + [R + paint.standoff; 0; 0], [-1; 0; 0], [0; 1; 0]);
% R3 waits at the park pose, away from R1's way down to the handover.
parkPose = pose_trans([0.40 0 0.20]) * gunPose;
approachPose = up(gunPose, [0.15 0 0]);
onBelt = @(x) pose_trans([x yIn belt + L]) * pose_rotx(pi);
% Caps stand on the assembler belt with the rear face up. The screwdriver of the
% dual head points upstream (-x); the next cap waits 0.30 m away.
capOnBelt = @(x) pose_from_z([x; yCap; belt + t], down, [1; 0; 0]);
capPick = pose_from_z([cfg.cell.capPickX; yCap; belt + t], down, [-1; 0; 0]);

% Parts. Housings ride on the input belt; screws are children of their housing
% at the pose they get under the screwdriver and stay hidden until then.
stl_shape(fullfile(geomDir, 'screw.stl'), 'cylinder', [5 4]);
stl_shape(fullfile(geomDir, 'box.stl'), 'tray', [box.size box.wall box.floor] * 1000);
stl_shape(fullfile(geomDir, 'lid.stl'), 'box', lid.size * 1000);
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
    cap.setPoseAbs(pose_si2rdk(capOnBelt(cfg.cell.capPickX - k * spacing)));
    RDK.setParam(sprintf('POSE Cap %d', k), pose_text(cap.PoseAbs()));
    attach_to_belt(cap, st.conveyorAssembler);
    for s = 1:2
        screw = add_part(RDK, fullfile(geomDir, 'screw.stl'), housing, sprintf('Screw %d.%d', k, s), [0.75 0.75 0.78 1]);
        screw.setPose(pose_si2rdk(motorAtHold \ pose_from_z(screwAt(:, s), [0; 1; 0], [1; 0; 0])));
        screw.setVisible(0);
    end
    part = add_part(RDK, fullfile(geomDir, 'box.stl'), st.world, sprintf('Box %d', k), [0.72 0.56 0.36 1]);
    part.setPoseAbs(pose_si2rdk(pose_trans(boxAt(k))));
    RDK.setParam(sprintf('POSE Box %d', k), pose_text(part.PoseAbs()));
    part = add_part(RDK, fullfile(geomDir, 'lid.stl'), st.world, sprintf('Lid %d', k), [0.66 0.50 0.32 1]);
    part.setPoseAbs(pose_si2rdk(pose_trans(lidStackAt(k))));
    RDK.setParam(sprintf('POSE Lid %d', k), pose_text(part.PoseAbs()));
end

% Targets (joint targets, deg).
frames = cellfun(@(name) RDK.AddFrame(name, st.world), {'R1 Targets', 'R2 Targets', 'R3 Targets', 'Conveyor Targets'}, ...
    'UniformOutput', false);
q.pickAbove = ik(r1, up(pickPose, [0 0 0.15]), grip1, zeros(1, 6));
q.pick = ik(r1, pickPose, grip1, q.pickAbove);
q.hold = ik(r1, holdPose, grip1, q.pickAbove);
q.hand = ik(r1, handPose, grip1, q.hold);
q.handUp = ik(r1, up(handPose, [0 0 0.15]), grip1, q.hand);
q.sideAbove = ik(r1, up(sidePose, [0 0 0.15]), grip1, q.handUp);
% Joint 6 turns away from its nearer limit so that a full turn fits.
dirJ6 = 1 - 2 * (q.hold(6) > 0);
tg = @(f, robot, name, joints) joint_target(RDK, frames{f}, robot, name, joints);
T1 = struct('pickAbove', tg(1, r1, 'R1 Pick Above', q.pickAbove), 'pick', tg(1, r1, 'R1 Pick', q.pick), ...
    'hold', tg(1, r1, 'R1 Hold', q.hold), 'hand', tg(1, r1, 'R1 Handover', q.hand), ...
    'handUp', tg(1, r1, 'R1 Handover Up', q.handUp), ...
    'sideAbove', tg(1, r1, 'R1 Side Grip Above', q.sideAbove), ...
    'side', tg(1, r1, 'R1 Side Grip', ik(r1, sidePose, grip1, q.sideAbove)), ...
    'sweepEnd', tg(1, r1, 'R1 Sweep End', q.hold + [0 0 0 0 0 360 * dirJ6]), 'home', tg(1, r1, 'R1 Home', home1));
placeAbove = cell(1, N);
place = cell(1, N);
for k = 1:N
    qa = ik(r1, up(placeAt(k), [0 0 0.15]), grip1, q.sideAbove);
    placeAbove{k} = tg(1, r1, sprintf('R1 Place %d Above', k), qa);
    place{k} = tg(1, r1, sprintf('R1 Place %d', k), ik(r1, placeAt(k), grip1, qa));
end
lidAbove = cell(1, N);
lidTake = cell(1, N);
closeAbove = cell(1, N);
closeOn = cell(1, N);
for k = 1:N
    T = cupAt(lidStackAt(k) + [0; 0; lid.size(3)]);
    qa = ik(r1, up(T, [0 0 0.10]), vac, q.sideAbove);
    lidAbove{k} = tg(1, r1, sprintf('R1 Lid %d Above', k), qa);
    lidTake{k} = tg(1, r1, sprintf('R1 Lid %d', k), ik(r1, T, vac, qa));
    T = cupAt(lidOnBox(k) + [0; 0; lid.size(3)]);
    qa = ik(r1, up(T, [0 0 0.10]), vac, qa);
    closeAbove{k} = tg(1, r1, sprintf('R1 Close %d Above', k), qa);
    closeOn{k} = tg(1, r1, sprintf('R1 Close %d', k), ik(r1, T, vac, qa));
end

q.capPre = ik(r2, up(capPose, [0 0.12 0]), grip2, zeros(1, 6));
q.capInsert = ik(r2, capPose, grip2, q.capPre);
q.capBack = ik(r2, up(capPose, [0 0.10 0]), grip2, q.capInsert);
T2 = struct('capPre', tg(2, r2, 'R2 Cap Pre', q.capPre), 'capInsert', tg(2, r2, 'R2 Cap Insert', q.capInsert), ...
    'capBack', tg(2, r2, 'R2 Cap Back', q.capBack), 'home', tg(2, r2, 'R2 Home', home2));
q.capAbove = ik(r2, up(capPick, [0 0 0.12]), grip2, zeros(1, 6));
T2.capAbove = tg(2, r2, 'R2 Cap Pick Above', q.capAbove);
T2.capTake = tg(2, r2, 'R2 Cap Pick', ik(r2, capPick, grip2, q.capAbove));
q.handPre = ik(r2, up(rearPose, [0 0.12 0]), grip2, q.capPre);
T2.handPre = tg(2, r2, 'R2 Handover Above', q.handPre);
q.handGrip = ik(r2, rearPose, grip2, q.handPre);
q.handPull = ik(r2, up(rearPose, pull), grip2, q.handGrip);
T2.handGrip = tg(2, r2, 'R2 Handover', q.handGrip);
T2.handPull = tg(2, r2, 'R2 Handover Pull', q.handPull);
T2.handBack = tg(2, r2, 'R2 Handover Back', ik(r2, up(rearPose, pull + [0 0.10 0]), grip2, q.handPull));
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
    moveJ(p1, T1.pickAbove);
    moveL(p1, T1.pick);
    call(p1, 'grab', num(k));
    signal(p1, 'PICKED', k);
    moveL(p1, T1.pickAbove);
    moveJ(p1, T1.hold);
    signal(p1, 'HELD', k);
    await(p1, 'ASSEMBLED', k);
    await(p1, 'GUN', k);
    p1.setSpeed(-1, rad2deg(paint.sweepSpeed));
    call(p1, 'paint_start', num(k));
    moveJ(p1, tg(1, r1, sprintf('R1 Gap Start %d', k), q.hold + [0 0 0 0 0 gapStart(k) * dirJ6]));
    call(p1, 'spray_off');
    moveJ(p1, tg(1, r1, sprintf('R1 Gap End %d', k), q.hold + [0 0 0 0 0 (gapStart(k) + rad2deg(paint.gapWidth)) * dirJ6]));
    call(p1, 'spray_on');
    moveJ(p1, T1.sweepEnd);
    call(p1, 'paint_end');
    p1.setSpeed(-1, jointSpeed);
    signal(p1, 'PAINTED', k);
    moveJ(p1, T1.hold);
    call(p1, 'inspect', num(k));
    signal(p1, 'REPAINT', k);
    await(p1, 'GUN2', k);
    call(p1, 'repaint', num(k));
    signal(p1, 'REPAINTED', k);
    await(p1, 'PARKED', k);
    moveJ(p1, T1.hand);
    signal(p1, 'HANDOVER', k);
    await(p1, 'TAKEN', k);
    moveL(p1, T1.handUp);
    moveJ(p1, T1.sideAbove);
    moveL(p1, T1.side);
    call(p1, 'regrip', num(k));
    signal(p1, 'REGRIPPED', k);
    await(p1, 'RELEASED', k);
    moveL(p1, T1.sideAbove);
    moveJ(p1, placeAbove{k});
    moveL(p1, place{k});
    call(p1, 'release', num(k));
    signal(p1, 'PLACED', k);
    moveL(p1, placeAbove{k});
    p1.setPoseTool(st.vacuumTool);
    moveJ(p1, lidAbove{k});
    moveL(p1, lidTake{k});
    call(p1, 'take_lid', num(k));
    moveL(p1, lidAbove{k});
    moveJ(p1, closeAbove{k});
    moveL(p1, closeOn{k});
    call(p1, 'close_box', num(k));
    moveL(p1, closeAbove{k});
    p1.setPoseTool(st.holderTool);
end
moveJ(p1, T1.home);
signal(p1, 'DONE', 1);

p2 = RDK.AddProgram('R2_Assembler', r2);
p2.setPoseTool(st.assemblerTool);
p2.setSpeed(500, jointSpeed);
fetch_cap(1);
for k = 1:N
    await(p2, 'HELD', k);
    moveL(p2, T2.capInsert);
    call(p2, 'fit_cap', num(k));
    moveL(p2, T2.capBack);
    p2.setPoseTool(st.driverTool);
    for s = 1:2
        moveJ(p2, screwAbove{s});
        call(p2, 'screw', num(k), num(s));
        moveL(p2, screwOn{s});
        moveL(p2, screwAbove{s});
    end
    p2.setPoseTool(st.assemblerTool);
    moveJ(p2, T2.home);
    signal(p2, 'ASSEMBLED', k);
    await(p2, 'HANDOVER', k);
    moveJ(p2, T2.handPre);
    moveL(p2, T2.handGrip);
    call(p2, 'take_motor', num(k));
    moveL(p2, T2.handPull);
    signal(p2, 'TAKEN', k);
    await(p2, 'REGRIPPED', k);
    moveL(p2, T2.handBack);
    signal(p2, 'RELEASED', k);
    moveJ(p2, T2.home);
    if k < N
        fetch_cap(k + 1);
    end
end

p3 = RDK.AddProgram('R3_Painter', r3);
p3.setPoseTool(st.tool);
p3.setSpeed(400, 120);
moveJ(p3, T3.park);
for k = 1:N
    await(p3, 'HELD', k);
    moveJ(p3, T3.approach);
    await(p3, 'ASSEMBLED', k);
    moveL(p3, T3.gun);
    signal(p3, 'GUN', k);
    await(p3, 'PAINTED', k);
    moveL(p3, T3.approach);
    await(p3, 'REPAINT', k);
    moveL(p3, T3.gun);
    signal(p3, 'GUN2', k);
    await(p3, 'REPAINTED', k);
    moveL(p3, T3.approach);
    moveJ(p3, T3.park);
    signal(p3, 'PARKED', k);
end

beltSpeed = 250;
convIn0 = st.conveyorIn.Joints();
pIn = RDK.AddProgram('Conveyor_In', st.conveyorIn);
pIn.setSpeed(beltSpeed, beltSpeed);
convCap0 = st.conveyorAssembler.Joints();
pCap = RDK.AddProgram('Conveyor_Assembler', st.conveyorAssembler);
pCap.setSpeed(beltSpeed, beltSpeed);
for k = 1:N
    moveJ(pIn, tg(4, st.conveyorIn, sprintf('Conveyor In %d', k), convIn0 + k * spacing * 1000));
    signal(pIn, 'IN', k);
    await(pIn, 'PICKED', k);
    moveJ(pCap, tg(4, st.conveyorAssembler, sprintf('Conveyor Assembler %d', k), convCap0 + k * spacing * 1000));
    signal(pCap, 'CAP_IN', k);
    await(pCap, 'CAP_PICKED', k);
end

events = RDK.AddFile(fullfile(cfg.root, 'scenario', 'cell_events.py'));
events.setName('cell_events');
main = RDK.AddProgram('Main');
call(main, 'reset');
for name = {'Conveyor_In', 'Conveyor_Assembler', 'R1_Holder', 'R2_Assembler', 'R3_Painter'}
    main.RunInstruction(name{1}, RDK.INSTRUCTION_START_THREAD);
end
% Stop holds the cell after the moves under way, Resume continues it (or starts
% Main when nothing runs), Reset ends every program and puts the cell back to the
% start. They are Python items: a program item belongs to a robot, and starting
% it would end the program that robot runs. They hand the action to a second
% copy of the script, because calls of one script item wait for each other.
control = RDK.AddFile(fullfile(cfg.root, 'scenario', 'cell_events.py'));
control.setName('cell_control');
for action = {'Stop', 'pause'; 'Resume', 'resume'; 'Reset', 'clear'}'
    file = fullfile(geomDir, [action{1} '.py']);
    writelines(["from robodk.robolink import Robolink"; sprintf("Robolink().RunProgram('cell_control(%s)')", action{2})], file);
    RDK.AddFile(file).setName(action{1});
end

% Data for cell_events (mm, deg) and the gap centres for the report (rad).
names = {'IN', 'PICKED', 'CAP_IN', 'CAP_PICKED', 'HELD', 'ASSEMBLED', 'GUN', 'PAINTED', 'REPAINT', 'GUN2', 'REPAINTED', 'PARKED', 'HANDOVER', 'TAKEN', 'REGRIPPED', 'RELEASED', 'PLACED'};
[kk, nn] = ndgrid(1:N, 1:numel(names));
signals = [arrayfun(@(i) sprintf('%s_%d', names{nn(i)}, kk(i)), 1:numel(kk), 'UniformOutput', false), {'DONE_1'}];
D = (R + paint.standoff) * 1000;
volume = [0 0 0, 4 0 0, 0 1 0, 1 0 0 1; 0 0 D, (L - G) * 500 + 5, 0, D, 0, 6, D, 1 0 0 1];
params = {'N_MOTORS', N; 'SIM_SPEED', cfg.cell.simSpeed; 'SIGNALS', strjoin(signals, ' ');
    'HOME R1 Holder', home1; 'HOME R2 Assembler', home2; 'HOME R3 Painter', home3;
    'HOME Conveyor In', convIn0; 'HOME Conveyor Assembler', convCap0;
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
r1.setJoints(home1);
r2.setJoints(home2);
r3.setJoints(home3);

    function fetch_cap(k)
        await(p2, 'CAP_IN', k);
        moveJ(p2, T2.capAbove);
        moveL(p2, T2.capTake);
        call(p2, 'take_cap', num(k));
        signal(p2, 'CAP_PICKED', k);
        moveL(p2, T2.capAbove);
        moveJ(p2, T2.capPre);
    end

    function moveJ(p, target)
        % Every move waits for RUN = 1, so Stop holds the cell after the moves under way.
        p.waitDI('RUN', '1', -1);
        p.addMoveJ(target);
    end

    function moveL(p, target)
        p.waitDI('RUN', '1', -1);
        p.addMoveL(target);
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
