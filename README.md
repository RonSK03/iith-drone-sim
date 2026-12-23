# IITH drone sim

## Setup

Fresh Ubuntu machine with an NVIDIA RTX GPU (the scripts accept NVIDIA's Isaac Sim license):

    ./setup/setup.sh          # Docker, Isaac Sim 5.1.0, Pegasus, solver libraries
    ./setup/run.sh test       # one headless lap
    ./setup/run.sh stream     # livestream, only reachable from your IP

Versions, ports and manual steps: `setup/SETUP.md`. Claude Code reads `CLAUDE.md` and does this by itself.

## Code

One entry point: `main.py`. What runs is set in `sim_config.py` (`RUN`). Run in the container (needs env `PUBLIC_IP`):

    cd /tmp && /isaac-sim/python.sh -B /isaac-sim/drone_ws/sim/main.py --/app/livestream/publicEndpointAddress=$PUBLIC_IP --/app/livestream/port=49100

Pipeline: open `worlds/<world>.usd` -> map `results/map_<world>.npz` (built only if missing) -> IRIS sets
`results/iris_<world>.npz` (grown if missing or out of date) -> GCS path `results/path_<world>.npz` (re-planned every run)
-> optional drone flying the path -> overlays. Bad `RUN` flag combinations stop before Isaac starts.
Control uses sensors only: Kalman filter mean (IMU + GPS) for position / velocity, IMU orientation + gyro for attitude.
The true state is used only for scoring / display (`[TRK]` error, `[ELL]` NEES, trail).

- `sim_config.py` - all settings, one section per topic: `SENSORS` (IMU / GPS per drone), `FILTER` (KF prior), `ELLIPSOID`
  (`k_sigma`, translucent colour / opacity), `MAPPING` (padding), `TRAJECTORY` (start / end), `PLANNING` (T / alpha / dt), `IRIS` (coverage), `GCS`,
  `WORLDS` (scan region + camera per world), `RUN` (world, planner, viewer + drone flags), `CONTROLLER`, `MPC`.
- `main.py` - the entry point.
- `drone/fpp_drone.py` - one Iris flying the path: `FppPathController` (KF inside the control loop, true state kept apart),
  spawn, teleport / respawn for the loop, `[TRK]` print.
- `viewer/draw.py` - debug-draw overlays (all boxes, path boxes, path, markers, trail, ellipsoid points) + `TranslucentEllipsoid`.
- `viewer/sets_view.py` - IRIS sets as see-through coloured solids; `RUN["show_all_sets"]`.
- `internal_controller.py` - Pegasus backend: reference trajectory, attitude loop, rotor speeds; position loop =
  `controllers/<CONTROLLER["controller"]>.py` (`mpc.py` linear MPC, `nonlinear_controller.py` PID).
- `estimators/simple_kalman_filter.py` - vanilla 6-state IMU + GPS Kalman filter (state [p, v], no bias), pure functions.
- `mapping/voxel_map.py` - colliders -> voxels -> padding -> free boxes `L, U`; `build_map.py` builds / saves a map
  (also standalone: `build_map.py [world.usd]`, headless).
- `mapping/iris_sets.py` - free space as convex sets: seed in no obstacle and no set -> Drake IRIS -> repeat until covered.
- `planning/plan_gcs.py` - `RUN["planner"] = "gcs"`: Drake GCS picks the sets, then a minimum-jerk Bezier path through them.
- `planning/plan_path.py` - `RUN["planner"] = "fpp"`: `plan(world, start, goal, T, alpha, dt)`: fastpathplanning through the free boxes, hover to hover
  (also standalone, uses `sim_config`).
- `fastpathplanning/` - plain copy of github.com/cvxgrp/fastpathplanning (v0.1.2, commit b2a7207); its solver libs live in
  `~/drone_ws/pylibs`.
- `worlds/` - saved USD worlds. `trajectories/` - old CSV trajectories (not used by `main.py`).

Older run scripts (multi-drone, CSV trajectories, HUD) were in `main_files/`, removed after commit ea0029d. Older work (voxel map
of the warehouse, arena builder, circle controller) is on branches `voxel-map` and `arena`.
