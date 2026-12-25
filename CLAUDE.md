# IITH drone sim: instructions for Claude

Isaac Sim 5.1 + Pegasus: one Iris quadrotor in a walled arena with pillars. The world is mapped, a path is planned through free
space, and the drone flies it using sensors only (IMU + GPS -> Kalman filter -> MPC). Everything runs in Docker, watched over WebRTC.
Settings: `sim_config.py`. Per-file description: `README.md`. Install, versions, ports: `setup/SETUP.md`.

## New machine: do this without asking for each step
When the user says "set it up", "run it" or similar, and it is not installed yet:

1. `./setup/setup.sh`: installs everything into Docker and `~/drone_ws`. Skips finished steps. Run it in the background: the
   image download is large. Exit code 3 = the NVIDIA driver was just installed: ask the user before rebooting, then run it again.
2. `./setup/run.sh test`: headless, no ports open. Must end with `TEST OK`. It uses `sim_config.py` as it is: with `run_drone`
   False it only checks map, planning and drawing, and says "view only".
3. `./setup/run.sh stream`: starts the livestream with the configs as they are.
4. Tell the user the server address it printed, and that they connect with NVIDIA's "Isaac Sim WebRTC Streaming Client"
   (not a browser tab): https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/download.html

Already installed: only step 3. Report the real results, including tracking errors, and say what could not be checked.

The repo owner (RonSK03) accepted NVIDIA's Isaac Sim license and approved `ACCEPT_EULA=Y` for their own machines (2026-12-23).
For anyone else, ask first.

## Folder layout
Repo (host: anywhere; container: `/isaac-sim/drone_ws/sim`):
- `main.py` entry point, `sim_config.py` all settings, `internal_controller.py` Pegasus backend (reference, attitude loop, rotors)
- `mapping/` `voxel_map.py` + `build_map.py` (colliders -> voxels -> padding -> free boxes), `iris_sets.py` (IRIS convex sets)
- `planning/` `plan_gcs.py` (Drake GCS through the IRIS sets), `plan_path.py` (FPP through the free boxes)
- `fastpathplanning/` copy of cvxgrp's FPP library; `controllers/` MPC + PID; `estimators/` Kalman filter; `drone/` spawn, KF in the
  loop, respawn; `viewer/` overlays (`draw.py`) and see-through sets (`sets_view.py`)
- `worlds/` USD worlds; `trajectories/` old CSVs, not used by `main.py`; `results/` generated, not in git; `setup/` install + run

Workspace (host: `~/drone_ws`; container: `/isaac-sim/drone_ws`): `PegasusSimulator/`, `pylibs/` (cvxpy, Drake, ...), `cache/`.

## How each part runs
`./setup/run.sh stream | status | logs | stop | test | shell`. The repo is mounted into the container, so after editing code or
`sim_config.py` just run `stream` again; no rebuild.

`main.py`: open `worlds/<world>.usd` -> map -> plan -> draw -> optional drone. What runs is `RUN` in `sim_config.py`:
- `planner`: `"gcs"`, `"fpp"` or None. The drone flies this planner's path.
- `show_path`, `show_both_paths` (GCS magenta, FPP black), `show_path_boxes`, `show_all_boxes` (FPP boxes), `show_all_sets` (IRIS)
- `run_drone`, `show_ellipse_points`, `show_ellipse_translucent`, `show_trail`, `loop`. Flags that do not fit together stop the start.

Mapping:
- `results/map_<world>.npz` is built from the open stage only if missing. After changing `MAPPING` or a world, delete it.
- `results/iris_<world>.npz` is grown when needed and regrown by itself when the map or `IRIS` settings change. Loop: seed = deepest
  uncovered free point (in no obstacle, in no set) -> Drake `Iris` -> repeat until `IRIS["coverage"]` is covered and all sets connect.

Planning: re-planned at every start -> `results/path_<world>.npz` (`t, p, v, a, j`, `box_ids`, `junctions`; `show_both_paths` saves
the second one as `path_<world>_<planner>.npz`). Both use `TRAJECTORY` (start / goal) and `PLANNING` (T, alpha, dt).
- GCS: shortest path over the sets, then a degree-7 Bezier per set (minimum alpha cost, continuous to jerk, times re-optimised).

Single steps, without a stream running (`map` needs `--gpus all`, the other two do not):

    W=~/drone_ws; C=/isaac-sim/drone_ws
    sudo docker run --rm --gpus all -e ACCEPT_EULA=Y -e OMNI_KIT_ALLOW_ROOT=1 -v $PWD:$C/sim -v $W/pylibs:$C/pylibs -w /tmp \
      --entrypoint /isaac-sim/python.sh iith-drone-sim:5.1.0 -B $C/sim/<script>

`<script>` = `mapping/build_map.py [$C/sim/worlds/<world>.usd]`, `mapping/iris_sets.py [world]`, `planning/plan_gcs.py` or
`planning/plan_path.py`. Each also saves a `.png` plot in `results/`.

## Conventions
- Do not change `sim_config.py` or the control code unless the user asks for it.
- Do what was asked and no more; ask before adding a feature the user did not name. Keep explanations short and plain.
- Every setting lives in `sim_config.py` with a comment; new display options are `RUN` flags like `show_all_boxes`.
- World frame in metres, z up. Map, boxes and sets describe where the drone CENTRE may be (obstacles are already padded).
- Control never uses the true state; that is for scoring and display only (`[TRK]`, `[ELL]`). Log tags: `[RUN] [MAP] [IRIS] [PLAN] [VIEW]`.
- The stream has no password. Always start it with `run.sh stream`, which limits it to the user's IP. Never open it to everyone.
- This repo is public: never commit IP addresses, tokens, emails or logs.
- Commits: author = the user's GitHub name + GitHub no-reply address (`gh api user` gives login and id), set for this repo only.
  Commit and push only when asked.

## Status (2026-12-25)
- Works: voxel map, IRIS sets, both planners, all overlays, MPC flight with KF, livestream, one-command setup.
- `single_drone_test_world`: 32 IRIS sets, 99.2 % covered. `warehouse_modified`: map and 33 sets built and checked, no flight tried.
- Config as left: drone flies the GCS path on the MPC in a loop. Shown: GCS path, only the sets it uses, trail, translucent KF ellipsoid.
- `show_path_boxes` with `show_both_paths`: each path gets its own sets / boxes, in the colour of its path.
- Default start / goal, T = 10 s: GCS 38.9 m, jerk cost 875; FPP 39.9 m, jerk cost 266. GCS takes a narrow gap between two pillars.
- Test laps on GCS paths: tracking error up to 2.5 m, more than the 1.65 m side padding. 4 laps on 2026-12-25: peaks 1.4-2.1 m, closest
  logged position about 0.5 m from a wall, near the goal (1 Hz log, drone centre). Contact between samples was not checked.
- MPC solve time rose from 1.0 to about 4.5 ms over 3 looped laps; cause not looked into. A restart resets it.

Next steps (ideas, nothing decided):
- Before flying GCS: raise `PLANNING["T"]` (about 15 s), or make GCS prefer wide, smooth routes instead of only short ones.
- Check flown laps for collisions; reduce the tracking error (2 Hz GPS noise is a large part of the estimate error).

## Known problems
- Viewer cannot connect: `run.sh status` first. No viewer and the sim running -> the cloud provider's firewall must allow inbound
  TCP 49100 and UDP 47998, or the user's IP changed -> `./setup/stream_firewall.sh <new ip>`. One viewer at a time.
- `docker` permission denied: use `sudo docker` (the scripts do).
- `ROS2 Bridge startup failed` in the log: harmless, ROS is not used.
- pip "dependency conflicts" during setup: harmless.
- numpy / scipy in `~/drone_ws/pylibs` must match Isaac's own versions (pinned in `setup.sh`). Solver is CLARABEL, not OSQP.
- `BadZipFile` / crash at a respawn: `results/path_<world>.npz` was rewritten while the sim was running. Do not run `main.py` or
  a planner by hand next to a stream (`run.sh test` is safe, it uses its own results folder).
- GCS returns a longer route than needed: `GCS["max_rounded_paths"]` too low (10 gave 41.4 m, 1000 gives 38.0 m).
- Reference flights on the FPP path (2026-12-23, `planner` "fpp", T = 10 s): mean tracking error 0.3-2.0 m, peaks 1.7-2.3 m near the
  goal; it differs per lap (random sensor noise, 2 Hz GPS). Similar numbers are normal, not an install problem.
