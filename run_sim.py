#!/usr/bin/env python
"""Entry point: start Isaac Sim with livestream, load the world, spawn drones, run the loop."""

# --- 1. Start Isaac Sim FIRST (headless) and set up the WebRTC livestream ---
# SimulationApp must be created before any other Isaac/Pegasus import, otherwise it crashes.
import os
from isaacsim import SimulationApp

import config  # plain settings file, safe to import before the app starts

launch_config = {"headless": True, "hide_ui": False, "width": 1280, "height": 720,
                 "renderer": "RaytracedLighting"}
# Full GUI experience (same editor UI as the desktop app, streamed) or the default minimal app
if config.GUI_MODE:
    simulation_app = SimulationApp(launch_config, experience=config.GUI_EXPERIENCE)
else:
    simulation_app = SimulationApp(launch_config)
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
simulation_app.set_setting("/app/window/drawMouse", True)
simulation_app.set_setting("/app/livestream/publicEndpointAddress", os.environ["PUBLIC_IP"])
simulation_app.set_setting("/app/livestream/port", config.LIVESTREAM_PORT)
enable_extension("omni.services.livestream.nvcf")

# --- 2. Now that the app runs, import the Isaac / Pegasus modules and our own spawn code ---
from pathlib import Path  # noqa: E402
import carb  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from omni.isaac.core.world import World  # noqa: E402
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface  # noqa: E402
from spawn import spawn_drone  # noqa: E402

RESULTS_DIR = Path(__file__).resolve().parent / "results"

# --- 3. Create the Pegasus interface and the physics World, then load our world USD ---
timeline = omni.timeline.get_timeline_interface()
pg = PegasusInterface()
pg._world = World(**pg._world_settings)
world = pg.world
if config.WORLD == "arena":
    # Room (floor + walls) + static pillars from config (see world.py); one drone at the origin
    from world import build_world  # noqa: E402
    from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
    build_world(config)
    set_camera_view(eye=[10.0, -10.0, 10.0], target=[0.0, 0.0, 0.0])
    drones = config.ARENA_DRONES
else:
    # load_asset references the file under /World/layout right away and raises on failure
    # (load_environment does the same, but deferred via asyncio and only warns on failure)
    pg.load_asset(config.WORLD_USD, "/World/layout")
    drones = config.DRONES

# --- 4. Spawn every drone of the chosen world (each gets a unique vehicle id) ---
for vehicle_id, entry in enumerate(drones):
    spawn_drone(entry, vehicle_id, RESULTS_DIR)

# --- 5. Initialise the robots, press play, and step physics until the app is closed ---
world.reset()

# --- 5b. Warehouse only: scan the stage for colliders inside the flight region -> results/scan.txt ---
if config.WORLD == "warehouse":
    from map_scan import scan_obstacles  # noqa: E402
    stage = omni.usd.get_context().get_stage()
    obstacles, n_empty = scan_obstacles(stage, config.FLIGHT_REGION)
    print(f"[map_scan] {len(obstacles)} colliders in FLIGHT_REGION ({n_empty} colliders skipped: empty bounds)")

    def _volume(ob):
        _, lo, hi = ob
        return (hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2])

    def _fmt(v):
        return "[" + ", ".join(f"{x:.3f}" for x in v) + "]"

    RESULTS_DIR.mkdir(exist_ok=True)
    with open(RESULTS_DIR / "scan.txt", "w") as f:
        f.write(f"# {len(obstacles)} colliders overlapping FLIGHT_REGION {config.FLIGHT_REGION}, largest first\n")
        f.write("# path | min xyz | max xyz | size xyz  (metres)\n")
        for path, lo, hi in sorted(obstacles, key=_volume, reverse=True):
            size = [h - l for l, h in zip(lo, hi)]
            f.write(f"{path} | {_fmt(lo)} | {_fmt(hi)} | {_fmt(size)}\n")

timeline.play()
while simulation_app.is_running():
    world.step(render=True)

# --- 6. Clean shutdown (controllers save their statistics on stop) ---
carb.log_warn("Simulation app is closing.")
timeline.stop()
simulation_app.close()
