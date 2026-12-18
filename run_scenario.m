% RUN_SCENARIO  Part 1 of the assignment: the cooperative motor cell, one command.
%   Builds the cell with its RoboDK programs (saved as istasyon.rdk) and runs
%   the program Main: three Epson C8 robots assemble, paint, inspect and pack
%   cfg.cell.nMotors motors. The same run starts in RoboDK with a right click
%   on Main, Run. Start RoboDK before running.
%   Inputs: none (parameters in config/project_config.m, cfg.cell)
%   Outputs: istasyon.rdk; results/scenario_report.csv, per motor: centre of
%   the unpainted strip and the angle where the camera found it (rad, R1
%   joint 6 from the start of the sweep), painted fraction seen there before
%   and after the repaint, and the cycle time from pick to place (s,
%   simulation clock). Stops with an error if a housing or its cap does not
%   end up in its box, or if a box is not closed by its lid.
root = fileparts(mfilename('fullpath'));
addpath(root);
setup_paths();
cfg = project_config();
if ~isfolder(cfg.paths.results)
    mkdir(cfg.paths.results);
end

RDK = rdk_connect();
build_station(RDK, cfg);
main = rdk_item(RDK, 'Main', RDK.ITEM_TYPE_PROGRAM);
RDK.setParam('DONE_1', '0');
main.RunProgram();
t0 = tic;
while ~strcmp(RDK.getParam('DONE_1'), '1')
    assert(toc(t0) < 900, 'run_scenario:timeout', 'The cell did not finish within 15 min.');
    pause(1);
end
inside = cfg.cell.box.size' * 1000 .* [0.5; 0.5; 1];
for k = 1:cfg.cell.nMotors
    box = rdk_item(RDK, sprintf('Box %d', k), RDK.ITEM_TYPE_OBJECT).PoseAbs();
    for name = {sprintf('Motor %d', k), sprintf('Cap %d', k)}
        part = rdk_item(RDK, name{1}, RDK.ITEM_TYPE_OBJECT).PoseAbs();
        d = part(1:3, 4) - box(1:3, 4);
        assert(all(abs(d(1:2)) < inside(1:2)) && d(3) > 0 && d(3) < inside(3), 'run_scenario:packing', ...
            '%s is not in its box.', name{1});
    end
    lid = rdk_item(RDK, sprintf('Lid %d', k), RDK.ITEM_TYPE_OBJECT).PoseAbs();
    d = lid(1:3, 4) - box(1:3, 4);
    assert(all(abs(d(1:2)) < 1) && abs(d(3) - inside(3)) < 1 && abs(lid(1:3, 1)' * box(1:3, 1)) > 0.999, ...
        'run_scenario:packing', 'Lid %d does not close its box.', k);
end

motor = (1:cfg.cell.nMotors)';
value = @(name) arrayfun(@(k) str2double(RDK.getParam(sprintf('%s_%d', name, k))), motor);
report = table(motor, value('GAP'), value('FOUND'), value('FRAC_GAP'), value('FRAC_AFTER'), ...
    (value('T_END') - value('T_START')) * cfg.cell.simSpeed, 'VariableNames', ...
    {'motor', 'gap_centre_rad', 'gap_found_rad', 'paint_fraction_gap', 'paint_fraction_after', 'cycle_time_s'});
disp(report);
writetable(report, fullfile(cfg.paths.results, 'scenario_report.csv'));
