#!/usr/bin/env python
"""
| File: 4_python_single_vehicle.py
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
simulation_app.set_setting("/app/window/drawMouse", True)
simulation_app.set_setting("/app/livestream/publicEndpointAddress", os.environ["PUBLIC_IP"])
simulation_app.set_setting("/app/livestream/port", 49100)
enable_extension("omni.services.livestream.nvcf")

# -----------------------------------
# The actual script should start here
# -----------------------------------
import omni.timeline
from omni.isaac.core.world import World

# Import the Pegasus API for simulating drones
from pegasus.simulator.params import ROBOTS, SIMULATION_ENVIRONMENTS
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface

# Import the custom python control backend
import sys, os
SIM_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))   # sim/ (this file is in sim/main_files/)
sys.path.insert(0, SIM_ROOT)
from controllers.nonlinear_controller import NonlinearController
import numpy as np

class CircleController(NonlinearController):
    """Tracks an endless horizontal circle: radius RAD, altitude ALT, angular speed OMEGA.

    INFINITE LOOP: the reference below is a pure cos/sin of time t, so it is periodic
    and has no end time. The drone keeps circling until the sim window/app is closed.
    One lap takes 2*pi/OMEGA seconds (= ~12.6 s with OMEGA = 0.5 rad/s).
    (No trajectory CSV is used, so NonlinearController's CSV index/end logic never applies.)
    """
    RAD, ALT, OMEGA = 2.0, 1.5, 0.5    # radius [m], altitude [m], angular speed [rad/s]

    def reset_statistics(self):
        # Pegasus calls backend.start() -> reset_statistics() when the timeline plays.
        # The parent sets total_time = -5.0 when there is no CSV, which would start the
        # circle at the far side (~(-1.6,-1.2)). Reset to 0 so t=0 -> (RAD, 0, ALT),
        # directly above the spawn point (2, 0). Setting it in __init__ gets overwritten.
        super().reset_statistics()
        self.total_time = 0.0

    # Desired position and its derivatives (vel, acc, jerk) as functions of time t.
    # Unbounded t -> the circle repeats forever.
    def pd(self, t, s, reverse=False):
        return np.array([self.RAD*np.cos(self.OMEGA*t), self.RAD*np.sin(self.OMEGA*t), self.ALT])
    def d_pd(self, t, s, reverse=False):
        return np.array([-self.RAD*self.OMEGA*np.sin(self.OMEGA*t), self.RAD*self.OMEGA*np.cos(self.OMEGA*t), 0.0])
    def dd_pd(self, t, s, reverse=False):
        return np.array([-self.RAD*self.OMEGA**2*np.cos(self.OMEGA*t), -self.RAD*self.OMEGA**2*np.sin(self.OMEGA*t), 0.0])
    def ddd_pd(self, t, s, reverse=False):
        return np.array([self.RAD*self.OMEGA**3*np.sin(self.OMEGA*t), -self.RAD*self.OMEGA**3*np.cos(self.OMEGA*t), 0.0])

# Auxiliary scipy and numpy modules
from scipy.spatial.transform import Rotation

# Use pathlib for parsing the desired trajectory from a CSV file
from pathlib import Path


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

        # Launch one of the worlds provided by NVIDIA
        self.pg.load_environment(SIMULATION_ENVIRONMENTS["Warehouse"])

        # Get the current directory used to read trajectories and save results
        self.curr_dir = SIM_ROOT                    # sim/: trajectories/, results/ live here

        # Create the vehicle 1
        # Try to spawn the selected robot in the world to the specified namespace
        config_multirotor1 = MultirotorConfig()
        config_multirotor1.backends = [CircleController(
            trajectory_file=None,
            results_file=self.curr_dir + "/results/single_statistics.npz",
            Ki=[0.5, 0.5, 0.5],
            Kr=[2.0, 2.0, 2.0]
        )]

        Multirotor(
            "/World/quadrotor1",
            ROBOTS['Iris'],
            0,
            [2.0, 0.0, 0.07],
            Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(),
            config=config_multirotor1,
        )

        # Reset the simulation environment so that all articulations (aka robots) are initialized
        self.world.reset()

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
