# IITH drone sim: instructions for Claude

Isaac Sim 5.1 + Pegasus: one Iris plans a path and flies it. Code overview: `README.md`. Settings: `sim_config.py`.

## New machine: do this without asking for each step
When the user says "set it up", "run it" or similar, and it is not installed yet:

1. `./setup/setup.sh`: installs everything into Docker and `~/drone_ws`. Skips finished steps. Run it in the background: the
   image download is large. Exit code 3 = the NVIDIA driver was just installed: ask the user before rebooting, then run it again.
2. `./setup/run.sh test`: one headless lap with no ports open. Must end with `TEST OK`.
3. `./setup/run.sh stream`: starts the livestream with the configs as they are.
4. Tell the user the server address it printed, and that they connect with NVIDIA's "Isaac Sim WebRTC Streaming Client"
   (not a browser tab): https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/download.html

Already installed: only step 3. Report the real results, including tracking errors, and say what could not be checked.

The repo owner (RonSK03) accepted NVIDIA's Isaac Sim license and approved `ACCEPT_EULA=Y` for their own machines (2026-12-23).
For anyone else, ask first.

## Daily use
`./setup/run.sh stream | status | logs | stop | test`. After editing the code or `sim_config.py`, run `stream` again: the repo is
mounted into the container, so no rebuild is needed. After changing `MAPPING` or a world, delete `results/map_<world>.npz`.

## Rules
- Do not change `sim_config.py` or the control code unless the user asks for it.
- The stream has no password. Always start it with `run.sh stream`, which limits it to the user's IP. Never open it to everyone.
- This repo is public: never commit IP addresses, tokens, emails or logs.
- Commits: author = the user's GitHub name + GitHub no-reply address (`gh api user` gives login and id), set for this repo only.
  Commit and push only when asked.

## Known problems
- Viewer cannot connect: `run.sh status` first. No viewer and the sim running -> the cloud provider's firewall must allow inbound
  TCP 49100 and UDP 47998, or the user's IP changed -> `./setup/stream_firewall.sh <new ip>`. One viewer at a time.
- `docker` permission denied: use `sudo docker` (the scripts do).
- `ROS2 Bridge startup failed` in the log: harmless, ROS is not used.
- pip "dependency conflicts" during setup: harmless.
- numpy / scipy in `~/drone_ws/pylibs` must match Isaac's own versions (pinned in `setup.sh`). Solver is CLARABEL, not OSQP.
- `BadZipFile` / crash at a respawn: `results/path_<world>.npz` was rewritten while the sim was running. Do not run `main.py` or
  `plan_path.py` by hand next to a stream (`run.sh test` is safe, it uses its own results folder).
- Reference flights (2026-12-23, default config): mean tracking error 0.3-2.0 m, peaks 1.7-2.3 m near the goal; it differs per lap
  (random sensor noise, 2 Hz GPS). Similar numbers are normal, not an install problem.
