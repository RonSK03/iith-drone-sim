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
- `voxel_map.py` - world-agnostic scanner: `build_occupancy(stage, region, res)` voxelizes all colliders in a region, `pad(grid, r)` inflates for drone size, `free_boxes(grid, min_size)` -> overlapping free boxes for the planner. Import after SimulationApp starts.

Older work (voxel map, arena builder, circle controller) is on branches `voxel-map` and `arena`.
