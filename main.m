% MAIN  Part 2 of the assignment: kinematic analysis of the Epson C8 painter robot.
%   Runs the tasks in order against RoboDK. Start RoboDK before running.
%   Inputs: none (parameters in config/project_config.m)
%   Outputs: tables and figures in results/ (SI units unless a column name
%   says otherwise); istasyon.rdk is built on the first run if it is missing.
root = fileparts(mfilename('fullpath'));
addpath(root);
setup_paths();
cfg = project_config();
if ~isfolder(cfg.paths.results)
    mkdir(cfg.paths.results);
end

ctx = open_station(cfg);
task1_mdh(ctx, cfg);
task2_fk_validation(ctx, cfg);
task3_jacobian_analytic(cfg);
task4_jacobian_compare(ctx, cfg);
task5_joint_trajectory(ctx, cfg);
task6_cartesian_trajectory(ctx, cfg);
singularity_demo(ctx, cfg);

fprintf('\nDone. Results are in %s\n', cfg.paths.results);
