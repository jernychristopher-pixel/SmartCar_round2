# Offline experiment tools

These scripts are the mapping/coverage test bench used while building the P1
map and the task-6 route. They are **not** started by any competition launch
file.

* `explore_mapping.py` – autonomous coverage explorer. Drives the simulated car
  through the semantic passable mask (`maps/fitted_traversability_demo.pgm`),
  chooses frontier targets with A*, and saves `seen`/`failed`/`blocked` masks
  next to the `--csv` log.
* `mapping_follow.py` – path follower used for scripted mapping runs
  (`--truth` uses Gazebo ground truth and is test-only).
* `plan_coverage_route.py` – builds the whole-site coverage route
  (`maps/routes/coverage_route.csv`).
* `check_p1_map.py` – P1 checker: passable-area coverage, obstacle IoU,
  format/origin/resolution.
* `render_coverage.py`, `build_plan_mask.py`, `build_combined_mask.py`,
  `verify_task6_route.py`, `prepare_task6_drive.py`, `odom_check.py`,
  `mapping_probe.py` – helpers for masks, route validation and odometry checks.

Outputs (csv/png/npy) live outside the repository in
`/home/jerry/SmartCar/22round2-lab/outputs/`. Run from that directory or pass
absolute paths.

Ground-truth poses are only used here, in the test bench; competition nodes
consume `/scan`, `/odom` and TF only.
