# IITH drone sim

Run scripts live in `main_files/`; everything they import or read (controllers, estimators, config, trajectories, results) is in `sim/` one level up (`SIM_ROOT` in each script).

- `main_files/` - runnable sims (headless + WebRTC livestream, need env `PUBLIC_IP`):
  - `single_drone_ellipse_test.py` - drone 1 looping a CSV trajectory, flown-path trail, Kalman filter ellipsoid (`k_sigma` from sim_config), HUD with true / mean / error / std / 3x3 position covariance.
  - `5_sensors.py` - same with 2 drones; ellipsoid for every drone in `FILTER["drones"]` (default: all spawned).
  - `5_trail.py` - 2 drones looping, live flown-path trails, IMU/GPS HUD (no filter).
  - `5_stream.py` - Pegasus example 5 (2 drones, pre-drawn planned paths) made headless + livestream.
  - `4_stream.py` - Pegasus example 4 (1 drone, `slow_xy_ellipse.csv`) headless + livestream.
  - `4_circle.py` - 1 drone circling forever (CircleController).
- `controllers/nonlinear_controller.py` - Pegasus NonlinearController (copied from PegasusSimulator/examples/utils)
- `estimators/simple_kalman_filter.py` - vanilla 6-state IMU+GPS Kalman filter (state [p, v], no bias), pure functions: `make_params`, `init_belief(prior, spawn, params, t0)`, `step(belief, sensor_type, data, t, params) -> new belief`, `position_belief(belief) -> (mu, Sigma)`, `nees_position`. The sim keeps each drone's belief.
- `sim_config.py` - all sim settings, one section per topic: `SENSORS[drone_id]["IMU"/"GPS"]` (every Pegasus key explicit; biases off, white noise only), `FILTER` (prior belief, optional `drones`), `ELLIPSOID` (`k_sigma`).
- `trajectories/` - CSV trajectories (Pegasus format).
- `worlds/` - saved USD worlds
- `mapping/` - static map for the planner. `voxel_map.py`: settings at the top (REGION, RES, MIN_BOX, SKIP_RIGID_BODIES); per-axis padding [x, y, z] from `sim_config.MAPPING["padding"]`; `scan_free_boxes(stage)` -> `L, U, info` (N x 3 box corners for fastpathplanning), `save_map` / `load_map` (.npz). `build_map.py [world.usd]` (headless, no stream) prints the scan stats and writes `results/map_<world>.npz` + `results/map_<world>.png` (top-down slices: obstacles, padding, boxes). Run: `cd /tmp && /isaac-sim/python.sh -B /isaac-sim/drone_ws/sim/mapping/build_map.py`. `view_map.py [world.usd]` streams the world with the saved boxes drawn as wireframes (live check; needs PUBLIC_IP). `view_path_boxes.py [world.usd]` streams only the boxes the planned path uses (`box_ids` in `path_<world>.npz`) + path + yellow transition points in the box overlaps.
- `planning/plan_path.py` - start/end from `sim_config.TRAJECTORY`; settings at the top (WORLD, T, ALPHA, DT); hover-to-hover (v = a = 0 at both ends). Loads `results/map_<world>.npz`, runs `fpp.SafeSet(L, U)` + `fpp.plan`, saves `results/path_<world>.npz` (t, p, v, a, j every DT) + `results/path_<world>.png`. No Isaac stage. Run: `cd /tmp && /isaac-sim/python.sh -B /isaac-sim/drone_ws/sim/planning/plan_path.py`
- `fastpathplanning/` - plain copy of github.com/cvxgrp/fastpathplanning (v0.1.2, commit b2a7207), editable. Not pip-installed: its solver libs (cvxpy 1.7.5, clarabel, ...) live in `~/drone_ws/pylibs`; in a script `sys.path[:0] = ["/isaac-sim/drone_ws/pylibs", "/isaac-sim/drone_ws/sim/fastpathplanning"]` then `import fastpathplanning as fpp`.

Older work (voxel map, arena builder, circle controller) is on branches `voxel-map` and `arena`.
