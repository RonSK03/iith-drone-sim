#!/usr/bin/env python
"""Entry point: start Isaac Sim with livestream, load the world, spawn drones, run the loop."""

# --- 1. Start Isaac Sim FIRST (headless) and set up the WebRTC livestream ---
# SimulationApp must be created before any other Isaac/Pegasus import, otherwise it crashes.
import os
from isaacsim import SimulationApp

import config  # plain settings file, safe to import before the app starts

simulation_app = SimulationApp({"headless": True, "hide_ui": False, "width": 1280, "height": 720,
                                "renderer": "RaytracedLighting"})
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
simulation_app.set_setting("/app/window/drawMouse", True)
simulation_app.set_setting("/app/livestream/publicEndpointAddress", os.environ["PUBLIC_IP"])
simulation_app.set_setting("/app/livestream/port", config.LIVESTREAM_PORT)
enable_extension("omni.services.livestream.nvcf")

# --- 2. Now that the app runs, import the Isaac / Pegasus modules and our own spawn code ---
from pathlib import Path  # noqa: E402
import carb  # noqa: E402
import omni.timeline  # noqa: E402
from omni.isaac.core.world import World  # noqa: E402
from pegasus.simulator.params import SIMULATION_ENVIRONMENTS  # noqa: E402
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface  # noqa: E402
from spawn import spawn_drone  # noqa: E402

RESULTS_DIR = Path(__file__).resolve().parent / "results"

# --- 3. Create the Pegasus interface and the physics World, then load the environment ---
timeline = omni.timeline.get_timeline_interface()
pg = PegasusInterface()
pg._world = World(**pg._world_settings)
world = pg.world
pg.load_environment(SIMULATION_ENVIRONMENTS[config.ENVIRONMENT])

# --- 4. Spawn every drone listed in config.DRONES (each gets a unique vehicle id) ---
for vehicle_id, entry in enumerate(config.DRONES):
    spawn_drone(entry, vehicle_id, RESULTS_DIR)

# --- 5. Initialise the robots, press play, and step physics until the app is closed ---
world.reset()
timeline.play()
while simulation_app.is_running():
    world.step(render=True)

# --- 6. Clean shutdown (controllers save their statistics on stop) ---
carb.log_warn("Simulation app is closing.")
timeline.stop()
simulation_app.close()
