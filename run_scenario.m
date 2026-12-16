% RUN_SCENARIO  Part 1 of the assignment: the cooperative motor cell, one command.
%   Builds the cell in RoboDK (saved as istasyon.rdk), then three Epson C8
%   robots assemble, paint and inspect cfg.cell.nMotors motors. Start RoboDK
%   before running.
%   Inputs: none (parameters in config/project_config.m, cfg.cell)
%   Outputs: istasyon.rdk; results/scenario_report.csv (gap found by the
%   camera, painted fractions, cycle times in s)
root = fileparts(mfilename('fullpath'));
addpath(root);
setup_paths();
cfg = project_config();
if ~isfolder(cfg.paths.results)
    mkdir(cfg.paths.results);
end

RDK = rdk_connect();
station = build_station(RDK, cfg);
report = run_cell(RDK, station, cfg);
disp(report);
writetable(report, fullfile(cfg.paths.results, 'scenario_report.csv'));
