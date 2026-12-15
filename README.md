# Robotic Arm Lab Project

MKT401 Robotics and Automation Systems lab assignment. A RoboDK cell in which three Epson C8 robots assemble, paint and inspect a small electric motor together (Part 1), and a MATLAB kinematic analysis of one of the robots: Modified DH model, forward kinematics, Jacobians, trajectories and singularities (Part 2).

## Requirements

- MATLAB (developed with R2026b) with the Symbolic Math Toolbox
- RoboDK 6.x
- RoboDK API for MATLAB (MATLAB Add-On "RoboDK API for MATLAB")
- The Epson C8 robot file from the RoboDK library (https://robodk.com/robot/Epson/C8), saved as `assets/robots/Epson-C8.robot`

## Units

All code works in SI units (m, rad, s). RoboDK uses mm and degrees; conversion happens only at the RoboDK boundary (`lib/units`).

## Running Part 2

Start RoboDK, then in MATLAB at the repository root run `main`. On the first run the station is built and saved as `istasyon.rdk`. From the command line:

```
matlab -batch "main"
```

| Task | Output in `results/` |
|---|---|
| 1. Modified DH table, comparison with RoboDK's frames, 6T_tool | `task1_mdh_comparison.csv`, `task1_frames.png` |
| 2. Forward kinematics against `robot.SolveFK` and `robot.Pose` | `task2_fk_validation.csv` |
| 3. Symbolic Jacobian, exported to `jacobian_analytic.m` | printed to the console |
| 4. Analytic vs RoboDK-frame vs finite-difference Jacobians, step size study | `task4_jacobian_compare.csv`, `task4_delta_effect.png` |
| 5. Cubic and quintic joint trajectories, via point, datasheet speed limits (`traj_joint.m`) | `task5_speed_check.csv`, `task5_single_segment.png`, `task5_via_point.png`, `task5_tcp_path.png`, `task5_summary.txt` |
| 6. Straight painting stroke: resolved rate, CLIK, `robot.SolveIK`, sampling time study (`traj_cart.m`) | `task6_ts_study.csv`, `task6_methods.csv`, `task6_ts_study.png`, `task6_errors.png`, `task6_path_3d.png` |
| 7. Singularities from det(J), shoulder singularity pass at 50/10/1 mm, DLS (`singularity_demo.m`) | `task7_singularities.txt`, `task7_summary.csv`, `task7_d50mm.png`, `task7_d10mm.png`, `task7_d1mm.png`, `task7_dls.png` |

Tasks 5-7 play their trajectories on the RoboDK robot. The playback sends one `setJoints` per sample followed by a pause, so it is slower than the planned motion; a screen recording does not show the real speed.

Joint convention: the MDH model (`epson_c8_mdh`) uses the same frames as RoboDK's Epson C8; RoboDK's positive directions of joints 2-6 are opposite to the MDH z axes, so `q_MDH = [1 -1 -1 -1 -1 -1]' .* q_RoboDK` (`joints_rdk2mdh`, `joints_mdh2rdk`).

## Running the tests

Tests in `tests/test_station_robodk.m` need a running RoboDK and are skipped otherwise.

From the repository root:

```
matlab -batch "addpath(pwd); setup_paths; assertSuccess(runtests('tests'))"
```

## Folders

| Folder | Content |
|---|---|
| `config/` | `project_config.m`: every parameter (paths, Epson C8 datasheet values) |
| `lib/` | Helpers: `kinematics/`, `pose/`, `units/`, `robodk/` |
| `analysis/` | Part 2 task scripts |
| `scenario/` | Part 1 station and robot sequences |
| `assets/` | Robot and end effector files |
| `tests/` | Automated tests |
| `results/` | Generated figures and tables (not committed) |
| `report/` | Report sources |
| `video/` | Screen recordings (not committed) |
| `tools/` | Submission packaging |
