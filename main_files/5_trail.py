#!/usr/bin/env python
"""
| File: 5_trail.py (based on 5_python_multi_vehicle.py: draws the flown path, loops forever)
| Author: Marcelo Jacinto and Joao Pinto (marcelo.jacinto@tecnico.ulisboa.pt, joao.s.pinto@tecnico.ulisboa.pt)
| License: BSD-3-Clause. Copyright (c) 2023, Marcelo Jacinto. All rights reserved.
| Description: This files serves as an example on how to use the control backends API to create a custom controller 
for the vehicle from scratch and use it to perform a simulation, without using PX4 nor ROS.
"""

# Imports to start Isaac Sim from this script
import carb
from isaacsim import SimulationApp
# Start Isaac Sim's simulation environment
# Note: this simulation app must be instantiated right after the SimulationApp import, otherwise the simulator will crash
# as this is the object that will load all the extensions and load the actual simulator.
import os
simulation_app = SimulationApp({"headless": True, "hide_ui": False, "width": 1280, "height": 720, "renderer": "RaytracedLighting"})
from isaacsim.core.utils.extensions import enable_extension
simulation_app.set_setting("/app/livestream/publicEndpointAddress", os.environ["PUBLIC_IP"])
simulation_app.set_setting("/app/livestream/port", 49100)
enable_extension("omni.services.livestream.nvcf")

# -----------------------------------
# The actual script should start here
# -----------------------------------
import omni.timeline
from omni.isaac.core.world import World

# Used for adding extra lights to the environment
import isaacsim.core.utils.prims as prim_utils

# Import the Pegasus API for simulating drones
from pegasus.simulator.params import ROBOTS
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
from pegasus.simulator.logic.sensors import IMU, GPS

# Import the custom python control backend
import sys, os
SIM_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))   # sim/ (this file is in sim/main_files/)
sys.path.insert(0, SIM_ROOT)
from controllers.nonlinear_controller import NonlinearController

# Auxiliary scipy and numpy modules
import numpy as np
from scipy.spatial.transform import Rotation

# Use pathlib for parsing the desired trajectory from a CSV file
from pathlib import Path

import random
import time
from isaacsim.util.debug_draw import _debug_draw

# On-screen sensor readout (text box drawn over the viewport, visible in the stream)
import omni.ui as ui
from omni.kit.viewport.utility import get_active_viewport_window


class LoopingController(NonlinearController):
    """NonlinearController that flies the CSV trajectory start->end, then back end->start, forever.
    leg = 0 while going forward, 1 while coming back; the app watches it to clear the trail."""

    def read_trajectory_from_csv(self, file_name: str):
        fwd = super().read_trajectory_from_csv(file_name)   # time-ascending, 15 cols
        self.leg_time = fwd[-1, 0]                           # duration of one leg (7.7 s)
        back = fwd[-2::-1].copy()                            # end->start, skip duplicated end row
        back[:, 0] = 2 * self.leg_time - back[:, 0]          # time keeps increasing: T .. 2T
        back[:, 4:7] *= -1                                   # velocity flips when played backwards
        back[:, 10:13] *= -1                                 # jerk flips; accel stays the same
        back[:, 14] *= -1                                    # yaw rate flips; yaw stays the same
        return np.vstack([fwd, back])

    @property
    def leg(self):
        return 0 if self.total_time < self.leg_time else 1

    def update(self, dt: float):
        # Wrap time after a full round trip so the trajectory repeats forever
        if self.reveived_first_state and self.total_time + dt >= 2 * self.leg_time:
            self.total_time -= 2 * self.leg_time
            self.index = 0
        super().update(dt)


class SensorLoopingController(LoopingController):
    """LoopingController that also keeps the latest reading of each sensor (self.last_IMU, self.last_GPS)."""

    def update_sensor(self, sensor_type, data):
        if not hasattr(self, "seen"): self.seen = set()
        if sensor_type not in self.seen:          # print each sensor's keys once
            print(sensor_type, "keys:", list(data.keys()), flush=True)
            self.seen.add(sensor_type)
        setattr(self, "last_" + sensor_type, data)  # self.last_IMU, self.last_GPS


class PegasusApp:
    """
    A Template class that serves as an example on how to build a simple Isaac Sim standalone App.
    """

    def __init__(self):
        """
        Method that initializes the PegasusApp and is used to setup the simulation environment.
        """

        # Acquire the timeline that will be used to start/stop the simulation
        self.timeline = omni.timeline.get_timeline_interface()

        # Start the Pegasus Interface
        self.pg = PegasusInterface()

        # Acquire the World, .i.e, the singleton that controls that is a one stop shop for setting up physics, 
        # spawning asset primitives, etc.
        self.pg._world = World(**self.pg._world_settings)
        self.world = self.pg.world

        # Add a custom light with a high-definition HDR surround environment of an exhibition hall,
        # instead of the typical ground plane
        prim_utils.create_prim(
            "/World/Light/DomeLight",
            "DomeLight",
            position=np.array([1.0, 1.0, 1.0]),
            attributes={
                "inputs:intensity": 5e3,
                "inputs:color": (1.0, 1.0, 1.0),
                "inputs:texture:file": "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/4.5/NVIDIA/Assets/Skies/Indoor/ZetoCGcom_ExhibitionHall_Interior1.hdr"
                # Alternative sky: https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/4.5/NVIDIA/Assets/Skies/Cloudy/abandoned_parking_4k.hdr
            }

            
        )

        # Get the current directory used to read trajectories and save results
        self.curr_dir = SIM_ROOT                    # sim/: trajectories/, results/ live here

        # Create the vehicle 1
        # Try to spawn the selected robot in the world to the specified namespace
        config_multirotor1 = MultirotorConfig()
        config_multirotor1.sensors = [IMU({"update_rate": 250.0}),
                              GPS({"update_rate": 10.0})]
        self.ctrl1 = SensorLoopingController(
            trajectory_file=self.curr_dir + "/trajectories/pitch_relay_90_deg_1.csv",
            results_file=None,
            Ki=[0.5, 0.5, 0.5],
            Kr=[2.0, 2.0, 2.0])
        config_multirotor1.backends = [self.ctrl1]

        Multirotor(
            "/World/quadrotor1",
            ROBOTS['Iris'],
            1,
            [0,-1.5, 8.0],
            Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(),
            config=config_multirotor1,
        )

        # Create the vehicle 2
        #Try to spawn the selected robot in the world to the specified namespace
        config_multirotor2 = MultirotorConfig()
        config_multirotor2.sensors = [IMU({"update_rate": 250.0}),
                              GPS({"update_rate": 10.0})]
        self.ctrl2 = LoopingController(
            trajectory_file=self.curr_dir + "/trajectories/pitch_relay_90_deg_2.csv",
            results_file=None,
            Ki=[0.5, 0.5, 0.5],
            Kr=[2.0, 2.0, 2.0])
        config_multirotor2.backends = [self.ctrl2]

        Multirotor(
            "/World/quadrotor2",
            ROBOTS['Iris'],
            2,
            [2.3,-1.5, 8.0],
            Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(),
            config=config_multirotor2,
        )

        # Set the camera to a nice position so that we can see the 2 drones almost touching each other
        self.pg.set_viewport_camera([7.53, -1.6, 4.96], [0.0, 3.3, 7.0])

        # Trail drawing: each drone leaves a line behind it as it flies (same colours as the original example)
        self.draw = _debug_draw.acquire_debug_draw_interface()
        self.trails = [
            {"ctrl": self.ctrl1, "color": (31/255, 119/255, 180/255, 1), "last": None, "leg": 0},  # blue
            {"ctrl": self.ctrl2, "color": (255/255, 0, 0, 1),            "last": None, "leg": 0},  # red
        ]
        self.trail_width = 5
        self.trail_min_step = 0.02   # [m] only add a segment once the drone moved this far

        # Sensor readout of drone 1, drawn in the top-left corner of the viewport
        self.hud_period = 0.2        # [s] wall time between text refreshes
        self.hud_last = 0.0
        self.build_hud()

        self.world.reset()

    def build_hud(self):
        self.hud_label = None
        vp = get_active_viewport_window()
        if vp is None:
            print("[HUD] no viewport window -> sensor readout disabled", flush=True)
            return
        frame = vp.get_frame("sensor_hud")
        with frame:
            with ui.VStack():
                with ui.HStack(height=0):
                    with ui.ZStack(width=ui.Pixel(470), height=ui.Pixel(190)):
                        ui.Rectangle(style={"background_color": 0xB0000000, "border_radius": 6})  # colours are 0xAABBGGRR
                        with ui.HStack():
                            ui.Spacer(width=10)
                            self.hud_label = ui.Label("Drone 1: waiting for sensors...",
                                                      alignment=ui.Alignment.LEFT_TOP,
                                                      style={"font_size": 18, "color": 0xFFFFFFFF})
                    ui.Spacer()
                ui.Spacer()
        print("[HUD] sensor readout added to viewport", flush=True)

    def update_hud(self):
        if self.hud_label is None or time.monotonic() - self.hud_last < self.hud_period:
            return
        self.hud_last = time.monotonic()
        imu = getattr(self.ctrl1, "last_IMU", None)
        gps = getattr(self.ctrl1, "last_GPS", None)
        lines = ["Drone 1 sensors"]
        if imu is not None:
            rpy = Rotation.from_quat(imu["orientation"]).as_euler("XYZ", degrees=True)
            acc, gyr = imu["linear_acceleration"], imu["angular_velocity"]
            lines += ["IMU  acc  [m/s2]   %7.2f %7.2f %7.2f" % tuple(acc),
                      "     gyro [rad/s]  %7.2f %7.2f %7.2f" % tuple(gyr),
                      "     r/p/y [deg]   %7.1f %7.1f %7.1f" % tuple(rpy)]
        else:
            lines.append("IMU  (no data yet)")
        if gps is not None:
            lines += ["GPS  lat %.7f  lon %.7f" % (gps["latitude"], gps["longitude"]),
                      "     alt %.2f m   speed %.2f m/s" % (gps["altitude"], gps["speed"]),
                      "     vel NED  %6.2f %6.2f %6.2f" % (gps["velocity_north"], gps["velocity_east"], gps["velocity_down"])]
        else:
            lines.append("GPS  (no data yet)")
        self.hud_label.text = "\n".join(lines)

    def update_trails(self):
        # A drone reached either end of its path -> wipe all trails and start fresh.
        # (debug_draw can only clear ALL lines; both trajectories are 7.7 s so the drones switch legs together.)
        if any(t["ctrl"].leg != t["leg"] for t in self.trails):
            self.draw.clear_lines()
            for t in self.trails:
                t["leg"] = t["ctrl"].leg
                t["last"] = None

        for t in self.trails:
            if not t["ctrl"].reveived_first_state:
                continue
            p = np.array(t["ctrl"].p, dtype=float)
            if t["last"] is None:
                t["last"] = p
            elif np.linalg.norm(p - t["last"]) >= self.trail_min_step:
                self.draw.draw_lines([tuple(t["last"])], [tuple(p)], [t["color"]], [self.trail_width])
                t["last"] = p

    def run(self):
        """
        Method that implements the application main loop, where the physics steps are executed.
        """

        # Start the simulation
        self.timeline.play()

        # The "infinite" loop
        while simulation_app.is_running():

            # Update the UI of the app and perform the physics step
            self.world.step(render=True)
            self.update_trails()
            self.update_hud()
        
        # Cleanup and stop
        carb.log_warn("PegasusApp Simulation App is closing.")
        self.timeline.stop()
        simulation_app.close()

def main():

    # Instantiate the template app
    pg_app = PegasusApp()

    # Run the application loop
    pg_app.run()

if __name__ == "__main__":
    main()