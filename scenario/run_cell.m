function report = run_cell(RDK, st, cfg)
% RUN_CELL  Produce cfg.cell.nMotors painted motors in the RoboDK cell.
%   report = run_cell(RDK, st, cfg)
%   Inputs:
%     RDK  Robolink object
%     st   struct from build_station
%     cfg  struct from project_config
%   Output:
%     report  table, one row per motor: centre of the random spray-off
%             window (rad of R1 joint 6 from the start of the sweep), angle
%             where the camera found the gap (rad), painted fraction seen at
%             the gap before and after the repaint, and the cycle time (s,
%             simulation clock scaled)
%   Sequence per motor (R1 holder, R2 assembler, R3 painter):
%     1. The input conveyor brings the housing; R1 picks it and holds it at
%        the work point while R2 fetches a cap from the table.
%     2. R2 presses the cap onto the held housing and drives two screws with
%        the screwdriver head of its dual tool.
%     3. The warning lamp turns red; R1 turns the motor about its axis (J6)
%        in front of R3's paint gun. The gun is off in a random window, which
%        leaves an unpainted strip. Meanwhile R2 fetches the next cap and the
%        conveyor brings the next housing.
%     4. R1 turns the motor in front of the fixed camera; the picture with
%        the least paint gives the gap, R1 turns the gap towards the gun and
%        R3 repaints it.
%     5. R1 puts the motor on the output conveyor, which carries it away.
%   Positions in this function are in m (SI) and converted with
%   pose_si2rdk; joint values sent to RoboDK are in deg.
rng(cfg.cell.seed);
RDK.setSimulationSpeed(cfg.cell.simSpeed);
geomDir = tempname;
mkdir(geomDir);
cleanup = onCleanup(@() rmdir(geomDir, 's'));
mot = cfg.cell.motor;
R = mot.radius;
L = mot.length;
t = mot.cap;
M = cfg.cell.workPoint;
belt = cfg.cell.beltHeight;
yIn = cfg.cell.conveyorIn(2, 4) + cfg.cell.beltLane;
yOut = cfg.cell.conveyorOut(2, 4) + cfg.cell.beltLane;
N = cfg.cell.nMotors;
paint = cfg.cell.paint;
r1 = st.holder;
r2 = st.assembler;
r3 = st.painter;
robots = {r1, r2, r3};
down = [0; 0; -1];

stl_shape(fullfile(geomDir, 'housing.stl'), 'cylinder', [R L] * 1000);
stl_shape(fullfile(geomDir, 'cap.stl'), 'cylinder', [R + 0.004, t] * 1000);
stl_shape(fullfile(geomDir, 'screw.stl'), 'cylinder', [5 4]);

% Parts: housings stand on the input belt with the gripped end up, caps lie on the table.
motors = cell(1, N);
caps = cell(1, N);
xIn = cfg.cell.pickX - (1:N) * cfg.cell.partSpacing;
xOut = nan(1, N);
tab = cfg.cell.capTable;
capPos = zeros(3, N);
for k = 1:N
    motors{k} = add_part('housing.stl', sprintf('Motor %d', k), [0.55 0.57 0.6 1]);
    motors{k}.setPoseAbs(pose_si2rdk(on_belt(xIn(k), yIn)));
    capPos(:, k) = [tab.centre(1) + (k - (N + 1) / 2) * tab.spacing; tab.centre(2); tab.size(3) + t];
    caps{k} = add_part('cap.stl', sprintf('Cap %d', k), [0.2 0.2 0.22 1]);
    caps{k}.setPoseAbs(pose_si2rdk(pose_from_z(capPos(:, k), down, [1; 0; 0])));
end
picked = false(1, N);
lastTick = tic;

r1.setSpeed(500, 150);
r2.setSpeed(500, 150);
r3.setSpeed(400, 120);
home = cellfun(@(r) r.Joints(), robots, 'UniformOutput', false);

% Poses (m): R1 holds the motor axis along +y with the open end towards R2.
pickPose = @(k) pose_from_z([cfg.cell.pickX; yIn; belt + L], down, [0; 1; 0]);
holdPose = pose_from_z(M - [0; L / 2; 0], [0; 1; 0], [1; 0; 0]);
placePose = pose_from_z([cfg.cell.placeX; yOut; belt + L + t], down, [0; 1; 0]);
front = M + [0; L / 2; 0];
capPose = pose_from_z(front + [0; t; 0], [0; -1; 0], [1; 0; 0]);
screwAt = [front + [mot.screwRadius; t; 0], front + [-mot.screwRadius; t; 0]];
gunPose = pose_from_z(M + [R + paint.standoff; 0; 0], [-1; 0; 0], [0; 1; 0]);
% R3 waits here and R1 pulls the motor in before it swings: the swing to the
% output belt passes the side of R3.
parkPose = pose_trans([0.40 0 0.20]) * gunPose;
retreatPose = pose_from_z([0; 0.30; 0.95], [0; 1; 0], [1; 0; 0]);
up = @(T, d) pose_trans(d) * T;

D = (R + paint.standoff) * 1000;
volume = [0 0 0, 4 0 0, 0 1 0, 1 0 0 1; 0 0 D, L * 500 + 5, 0, D, 0, 6, D, 1 0 0 1]';

report = table('Size', [N 6], 'VariableTypes', repmat({'double'}, 1, 6), 'VariableNames', ...
    {'motor', 'gap_centre_rad', 'gap_found_rad', 'paint_fraction_gap', 'paint_fraction_after', 'cycle_time_s'});
r2Holding = 0;
dirJ6 = 1;
for k = 1:N
    tCycle = tic;
    % 1. pick and hold; R2 fetches the cap unless it already holds it
    fprintf('Motor %d: pick and hold\n', k);
    advance_input();
    capSteps = {};
    if r2Holding ~= k
        capSteps = fetch_steps(k);
    end
    run_parallel(robots, {[pick_steps(k), {mj(r1, holdPose)}], capSteps, {mj(r3, parkPose)}}, @tick);
    % 2. cap and screws; R3 approaches
    fprintf('Motor %d: cap and screws\n', k);
    run_parallel(robots, {{}, assemble_steps(k), {mj(r3, up(gunPose, [0.15 0 0]))}}, @tick);
    % 3. paint with a random gap while R2 fetches the next cap
    fprintf('Motor %d: painting\n', k);
    j0 = r1.Joints();
    dirJ6 = 1 - 2 * (j0(6) > 0);
    gapStart = rand * (360 - rad2deg(paint.gapWidth));
    spray = RDK.Spray_Add(st.tool, motors{k}, 'ELLYPSE PROJECT PARTICLE=SPHERE(3,6) STEP=8x8 RAND=1', volume);
    sweep = {act(@() r1.setSpeedJoints(rad2deg(paint.sweepSpeed))), act(@() lamp(true)), ...
        act(@() spray_state(spray, true)), j6(j0, gapStart), ...
        act(@() spray_state(spray, false)), j6(j0, gapStart + rad2deg(paint.gapWidth)), ...
        act(@() spray_state(spray, true)), j6(j0, 360), act(@() spray_state(spray, false)), act(@() lamp(false)), ...
        act(@() r1.setSpeedJoints(150))};
    nextCap = {};
    if k < N
        nextCap = fetch_steps(k + 1);
    end
    run_parallel(robots, {{}, {}, {ml(r3, gunPose)}}, @tick);
    run_parallel(robots, {sweep, nextCap, {}}, @tick);
    % 4. inspect, repaint the gap
    fprintf('Motor %d: inspection\n', k);
    run_parallel(robots, {{j6(j0, 0)}, {}, {ml(r3, up(gunPose, [0.15 0 0]))}}, @tick);
    [found, fGap] = inspect(j0);
    w = in_range(j0, mod(found - 180, 360) + [-35 35]);
    repaint = {j6(j0, w(1)), act(@() r1.setSpeedJoints(rad2deg(paint.sweepSpeed))), ...
        act(@() lamp(true)), act(@() spray_state(spray, true)), j6(j0, w(2)), ...
        act(@() spray_state(spray, false)), act(@() lamp(false)), act(@() r1.setSpeedJoints(150)), j6(j0, found)};
    run_parallel(robots, {{}, {}, {ml(r3, gunPose)}}, @tick);
    run_parallel(robots, {repaint, {}, {}}, @tick);
    run_parallel(robots, {{}, {}, {ml(r3, up(gunPose, [0.15 0 0])), mj(r3, parkPose)}}, @tick);
    fAfter = paint_fraction();
    % 5. place on the output conveyor
    fprintf('Motor %d: place on the output conveyor\n', k);
    run_parallel(robots, {place_steps(k), {}, {}}, @tick);
    report(k, :) = {k, deg2rad(gapStart) + paint.gapWidth / 2, deg2rad(mod(found - 180, 360)), fGap, fAfter, ...
        toc(tCycle) * cfg.cell.simSpeed};
end
run_parallel(robots, {{mj(r1, home{1})}, {mj(r2, home{2})}, {}}, @tick);
for k = 1:120
    tick();
end
st.camera.setParam('Open', '0');

    function item = add_part(file, name, color)
        item = RDK.AddFile(fullfile(geomDir, file), st.world);
        item.setName(name);
        item.setColor(color);
    end

    function T = on_belt(x, y)
        T = pose_trans([x y belt + L]) * pose_rotx(pi);
    end

    function f = mj(robot, target)
        if isequal(size(target), [4 4])
            f = @() robot.MoveJ(front_joints(robot, target), 0);
        else
            f = @() robot.MoveJ(target, 0);
        end
    end

    function q = front_joints(robot, T)
        % Front, elbow-up IK solution closest to the current joints (deg). With a
        % pose target RoboDK chose rear, over-the-head solutions that fold the
        % tool into the forearm.
        flange = pose_rdk2si(robot.PoseAbs()) \ T / pose_rdk2si(robot.PoseTool());
        sols = robot.SolveIK_All(pose_si2rdk(flange));
        assert(~isempty(sols), 'run_cell:unreachable', '%s cannot reach the target', robot.Name());
        sols = sols(1:6, :)';
        [arms, ~, idx] = unique(round(sols(:, 2:3), 3), 'rows');
        front = false(size(arms, 1), 1);
        for a = 1:size(arms, 1)
            c = robot.JointsConfig(sols(find(idx == a, 1), :));
            front(a) = ~any(c(1:2));
        end
        cost = sum(abs(sols - robot.Joints()), 2) + 1e4 * ~front(idx);
        [~, i] = min(cost);
        q = sols(i, :);
    end

    function f = ml(robot, T)
        f = @() robot.MoveL(pose_si2rdk(T), 0);
    end

    function f = act(fn)
        f = @() fn();
    end

    function f = j6(j0, offsetDeg)
        % Joint 6 turns away from its nearer limit so that a full turn fits.
        j = j0;
        j(6) = j0(6) + dirJ6 * offsetDeg;
        f = @() r1.MoveJ(j, 0);
    end

    function a = in_range(j0, a)
        % Shift J6 offsets (deg) by a full turn when they would leave the joint range.
        lim = rad2deg(cfg.c8.jointLimits(6, :));
        for s = [0 360 -360]
            q = j0(6) + dirJ6 * (a + s);
            if all(q >= lim(1) & q <= lim(2))
                a = a + s;
                return
            end
        end
        error('run_cell:j6range', 'J6 offsets %s deg do not fit the joint range', mat2str(a));
    end

    function steps = pick_steps(k)
        steps = {mj(r1, up(pickPose(k), [0 0 0.15])), ml(r1, pickPose(k)), ...
            act(@() grab(motors{k}, st.holderTool, k)), ml(r1, up(pickPose(k), [0 0 0.15]))};
    end

    function steps = fetch_steps(k)
        % The screwdriver of the dual head points to -x, where the caps already taken stood.
        T = pose_from_z(capPos(:, k), down, [-1; 0; 0]);
        steps = {act(@() r2.setPoseTool(st.assemblerTool)), mj(r2, up(T, [0 0 0.12])), ml(r2, T), ...
            act(@() take_cap(k)), ml(r2, up(T, [0 0 0.12])), mj(r2, up(capPose, [0 0.12 0]))};
    end

    function steps = assemble_steps(k)
        steps = {ml(r2, capPose), act(@() fit_cap(k)), ml(r2, up(capPose, [0 0.10 0])), ...
            act(@() r2.setPoseTool(st.driverTool))};
        for s = 1:2
            T = pose_from_z(screwAt(:, s), [0; -1; 0], [1; 0; 0]);
            % The 4 mm screw head stands on the cap; the bit stops 1 mm above it.
            steps = [steps, {mj(r2, up(T, [0 0.06 0])), act(@() add_screw(k, screwAt(:, s))), ...
                ml(r2, up(T, [0 0.005 0])), ml(r2, up(T, [0 0.06 0]))}]; %#ok<AGROW>
        end
        steps = [steps, {act(@() r2.setPoseTool(st.assemblerTool)), mj(r2, home{2})}];
    end

    function steps = place_steps(k)
        steps = {mj(r1, retreatPose), mj(r1, up(placePose, [0 0 0.15])), ml(r1, placePose), act(@() release_motor(k)), ...
            ml(r1, up(placePose, [0 0 0.15]))};
        if k < N
            steps = [steps, {mj(r1, up(pickPose(k + 1), [0 0 0.15]))}];
        end
    end

    function grab(part, tool, k)
        part.setParentStatic(tool);
        picked(k) = true;
    end

    function take_cap(k)
        caps{k}.setParentStatic(st.assemblerTool);
        r2Holding = k;
    end

    function fit_cap(k)
        caps{k}.setParentStatic(motors{k});
        r2Holding = 0;
    end

    function add_screw(k, p)
        screw = add_part('screw.stl', sprintf('Screw %d', k), [0.75 0.75 0.78 1]);
        screw.setPoseAbs(pose_si2rdk(pose_from_z(p, [0; 1; 0], [1; 0; 0])));
        screw.setParentStatic(motors{k});
    end

    function release_motor(k)
        motors{k}.setParentStatic(st.world);
        xOut(k) = cfg.cell.placeX;
    end

    function lamp(on)
        if on
            st.lamp.setColor([1 0.1 0.05 1]);
        else
            st.lamp.setColor([0.5 0.5 0.5 1]);
        end
    end

    function spray_state(id, on)
        if on
            RDK.Spray_SetState(RDK.SPRAY_ON, id);
        else
            RDK.Spray_SetState(RDK.SPRAY_OFF, id);
        end
    end

    function advance_input()
        waiting = find(~picked);
        xIn(waiting) = cfg.cell.pickX - (0:numel(waiting) - 1) * cfg.cell.partSpacing;
    end

    function tick()
        % Move the parts on both belts towards their targets at 0.25 m/s (simulation time).
        dt = toc(lastTick) * cfg.cell.simSpeed;
        lastTick = tic;
        step = 0.25 * dt;
        for i = 1:N
            if ~picked(i)
                move_on_belt(motors{i}, xIn(i), step);
            elseif ~isnan(xOut(i))
                move_on_belt(motors{i}, cfg.cell.placeX + 0.25 * (nnz(~isnan(xOut)) - rank_out(i)) + 0.25, step);
            end
        end
    end

    function n = rank_out(i)
        n = nnz(~isnan(xOut(1:i)));
    end

    function move_on_belt(part, xTarget, step)
        T = part.PoseAbs();
        x = T(1, 4) / 1000;
        if abs(xTarget - x) > 1e-4
            T(1, 4) = 1000 * (x + sign(xTarget - x) * min(step, abs(xTarget - x)));
            part.setPoseAbs(T);
        end
    end

    function [found, fGap] = inspect(j0)
        % R1 turns the motor in front of the camera; the picture with the
        % least red in its centre shows the gap. Returns the J6 offset (deg)
        % that faces the gap to the camera and the painted fraction there.
        st.camera.setParam('Open', '1');
        % Sent while the window is open, so that snapshots keep 640x480 px; otherwise
        % they take the size of the window, which the window manager may open at 100x75 px.
        st.camera.setParam('Settings', 'SIZE=640x480 SNAPSHOT=640x480 WINDOWFIXED');
        pause(2);
        angles = 0:rad2deg(paint.inspectStep):359;
        frac = zeros(size(angles));
        for a = 1:numel(angles)
            r1.MoveJ(j0 + [0 0 0 0 0 dirJ6 * angles(a)]);
            frac(a) = paint_fraction();
        end
        fprintf('  painted fraction every %.3f rad: %s\n', paint.inspectStep, mat2str(frac, 2));
        [fGap, i] = min(frac);
        found = angles(i);
        r1.MoveJ(j0 + [0 0 0 0 0 dirJ6 * found]);
    end

    function f = paint_fraction()
        fileName = fullfile(geomDir, 'inspection.png');
        RDK.Cam2D_Snapshot(fileName, st.camera);
        img = double(imread(fileName));
        [h, w, ~] = size(img);
        % The motor axis is horizontal in the picture. Narrow band facing the camera
        % (about +-10 deg of the surface), so that the 50 deg gap fills it.
        roi = img(round(0.46 * h):round(0.54 * h), round(0.40 * w):round(0.60 * w), :);
        red = roi(:, :, 1) > 150 & roi(:, :, 2) < 90 & roi(:, :, 3) < 90;
        f = nnz(red) / nnz(red | sum(roi, 3) > 120);
    end
end
