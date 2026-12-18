# Robotic Arm Lab Project

MKT401 Robotics and Automation Systems lab assignment. A RoboDK cell in which three Epson C8 robots assemble, paint, inspect and pack a small DC motor together (Part 1), and a MATLAB kinematic analysis of one of the robots: Modified DH model, forward kinematics, Jacobians, trajectories and singularities (Part 2).

## Requirements

- MATLAB (developed with R2026b) with the Symbolic Math Toolbox
- RoboDK 6.x
- RoboDK API for MATLAB (MATLAB Add-On "RoboDK API for MATLAB")
- The Epson C8 robot file from the RoboDK library (https://robodk.com/robot/Epson/C8), saved as `assets/robots/Epson-C8.robot`
- The RS-755 DC motor model from GrabCAD (https://grabcad.com/library/dc-motor-rs755-21b-1), saved as `assets/parts/RS755-21B.STEP`; `tools/make_motor_parts` turns it into the housing and end cap meshes in `assets/parts/` (RoboDK must be running)

## Units

All code works in SI units (m, rad, s). RoboDK uses mm and degrees; conversion happens only at the RoboDK boundary (`lib/units`).

## Running Part 1

Start RoboDK, then in MATLAB at the repository root run `run_scenario`. It builds the cell, saves it as `istasyon.rdk` and produces `cfg.cell.nMotors` motors (3 by default, about 3 min with the build at simulation speed 3). From the command line:

```
matlab -batch "run_scenario"
```

The cell runs as RoboDK programs, so the saved station also runs without MATLAB: open `istasyon.rdk` and right-click `Main` → Run.

The Python items next to `Main` control a run at any moment (right-click → Run Python Script): `Stop` holds the cell after the moves under way, `Resume` continues it (or starts `Main` again when nothing runs, e.g. after a reset), `Reset` ends every program and puts the parts and robots back to the start. `Main` turns off the display of coordinate systems in RoboDK (`ShowCoords`), because the robots keep showing their active frame and tool even when every frame is hidden; `RDK.Command('ShowCoords', '1')` turns it back on.

| Robot | End effector | Work |
|---|---|---|
| R1 Holder | Parallel gripper and a suction cup on the side of the gripper body | Picks the housing from the input conveyor, holds it at the work point, turns it about J6 in front of the paint gun and the camera, hands the painted motor to R2, grips it again from above on its unpainted front band, lays it flat into its box on the pallet and closes the box with a lid from the lid stand |
| R2 Assembler | Dual head: gripper and screwdriver | Takes a cap from its own conveyor, presses it onto the held housing, drives two screws; holds the painted motor by its cap while R1 grips it again, then takes the next cap |
| R3 Painter | Paint gun (`Paint Gun`, the robot analysed in Part 2) | Paints the turning motor while the warning lamp is red; the gun is switched off in a random window, which leaves an unpainted strip |

A fixed camera looks at the work point. R1 turns the motor in front of it in 20 deg steps; the picture with the least paint gives the strip, R1 turns it towards the gun and R3 repaints it. `results/scenario_report.csv` lists per motor the centre of the unpainted strip, the angle found by the camera (rad), the painted fraction seen there before and after the repaint, and the cycle time (s). Parameters: `cfg.cell` in `config/project_config.m`.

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
| 7. Singularities from det(J), shoulder singularity pass at 50/10/1 mm, DLS (`singularity_demo.m`) | `task7_singularities.txt`, `task7_summary.csv`, `task7_d50mm.png`, `task7_d10mm.png`, `task7_d1mm.png`, `task7_dls.png`, `task7_dls_clik.png` |

Tasks 5-7 play their trajectories on the RoboDK robot. The playback sends one `setJoints` per sample followed by a pause, so it is slower than the planned motion; a screen recording does not show the real speed.

Joint convention: the MDH model (`epson_c8_mdh`) uses the same frames as RoboDK's Epson C8; RoboDK's positive directions of joints 2-6 are opposite to the MDH z axes, so `q_MDH = [1 -1 -1 -1 -1 -1]' .* q_RoboDK` (`joints_rdk2mdh`, `joints_mdh2rdk`).

## Recording the videos

Each video can be produced on its own while RoboDK is being screen-recorded, from the repository root.

Part 1 scenario (or open `istasyon.rdk` in RoboDK and run `Main`):

```
matlab -batch "run_scenario"
```

Joint-space trajectory (Task 5):

```
matlab -batch "setup_paths; cfg = project_config(); task5_joint_trajectory(open_station(cfg), cfg);"
```

Cartesian trajectory (Task 6):

```
matlab -batch "setup_paths; cfg = project_config(); task6_cartesian_trajectory(open_station(cfg), cfg);"
```

Singularity pass (Task 7):

```
matlab -batch "setup_paths; cfg = project_config(); singularity_demo(open_station(cfg), cfg);"
```

RoboDK draws the paint particles only on parts close to the view (about 0.7 m in the camera pictures); zoom in on the work point and the handover for the Part 1 recording. The inspection camera view is docked inside the RoboDK window (a separate window would be tiled next to RoboDK by tiling window managers); its snapshots are 320x240 px.

## Report and submission

The report (`report/rapor.tex`, Turkish) takes its plots from `results/`, so run `main` first. Build it with LaTeX (TeX Live with Turkish support):

```
cd report && latexmk -pdf rapor.tex
```

With the recordings in `video/`, pack everything that is handed in (report, `istasyon.rdk`, code, videos) into `MKT401_submission.zip`:

```
matlab -batch "addpath('tools'); make_submission"
```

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
| `assets/` | Robot and end effector files, motor part meshes (`parts/`) |
| `tests/` | Automated tests |
| `results/` | Generated figures and tables (not committed) |
| `report/` | Report sources |
| `video/` | Screen recordings (not committed) |
| `tools/` | Submission packaging, motor part meshes from the RS-755 STEP model (`make_motor_parts`) |
