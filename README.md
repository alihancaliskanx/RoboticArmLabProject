# Robotic Arm Lab Project

MKT401 Robotics and Automation Systems lab assignment. A RoboDK cell in which three Epson C8 robots assemble, paint and inspect a small electric motor together (Part 1), and a MATLAB kinematic analysis of one of the robots: Modified DH model, forward kinematics, Jacobians, trajectories and singularities (Part 2).

## Requirements

- MATLAB (developed with R2026b) with the Symbolic Math Toolbox
- RoboDK 6.x
- RoboDK API for MATLAB (MATLAB Add-On "RoboDK API for MATLAB")
- The Epson C8 robot file from the RoboDK library (https://robodk.com/robot/Epson/C8), saved as `assets/robots/Epson-C8.robot`

## Units

All code works in SI units (m, rad, s). RoboDK uses mm and degrees; conversion happens only at the RoboDK boundary (`lib/units`).

## Running the tests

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
