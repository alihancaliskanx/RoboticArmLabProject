% RUN_SCENARIO  Part 1 of the assignment: the cooperative motor cell, one command.
%   Builds the cell with its RoboDK programs (saved as istasyon.rdk) and runs
%   the program Main: three Epson C8 robots assemble, paint and inspect
%   cfg.cell.nMotors motors. The same run starts in RoboDK with a right click
%   on Main, Run. Start RoboDK before running.
%   Inputs: none (parameters in config/project_config.m, cfg.cell)
%   Outputs: istasyon.rdk; results/scenario_report.csv, per motor: centre of
%   the unpainted strip and the angle where the camera found it (rad, R1
%   joint 6 from the start of the sweep), painted fraction seen there before
%   and after the repaint, and the cycle time from pick to place (s,
%   simulation clock)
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

motor = (1:cfg.cell.nMotors)';
value = @(name) arrayfun(@(k) str2double(RDK.getParam(sprintf('%s_%d', name, k))), motor);
report = table(motor, value('GAP'), value('FOUND'), value('FRAC_GAP'), value('FRAC_AFTER'), ...
    (value('T_END') - value('T_START')) * cfg.cell.simSpeed, 'VariableNames', ...
    {'motor', 'gap_centre_rad', 'gap_found_rad', 'paint_fraction_gap', 'paint_fraction_after', 'cycle_time_s'});
disp(report);
writetable(report, fullfile(cfg.paths.results, 'scenario_report.csv'));
