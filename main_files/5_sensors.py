#!/usr/bin/env python
"""
| File: 5_sensors.py (based on 5_trail.py: + IMU/GPS readout and a covariance ellipsoid per filtered drone,
|       filter = estimators/simple_kalman_filter.py, settings = sim_config.py)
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


# ==================== ELLIPSOID START (1/4): settings + math ====================
N_RING = 60                                      # n: points per ring

# Sensor + filter settings live in sim_config.py; the filter itself is estimators/simple_kalman_filter.py
from sim_config import SENSORS, FILTER, ELLIPSOID
K_SIGMA = ELLIPSOID["k_sigma"]                   # k: sigma level of the drawn ellipsoid (sim_config)
from estimators import simple_kalman_filter as skf


def ellipsoid_points(mu, Sigma, k, n=N_RING):
    """mu (3,) mean, Sigma (3,3) covariance, k sigma level -> lam, E, r, tips (6,3), rings (3n,3)"""
    # 1. Eigen-decomposition
    lam, E = np.linalg.eigh(Sigma)               # Sigma = E diag(lam) E^T,  column E[:, i] = axis i
    # 2. Radii
    r = k * np.sqrt(lam)                         # r_i = k * sqrt(lam_i)
    # 3. The 6 axis tips
    tips = []
    for i in range(3):
        tips.append(mu + r[i] * E[:, i])         # tip_i+ = mu + r_i E[:, i]
        tips.append(mu - r[i] * E[:, i])         # tip_i- = mu - r_i E[:, i]
    # 4. Three rings, n points each
    theta = np.linspace(0.0, 2 * np.pi, n, endpoint=False)   # theta in [0, 2pi), n samples
    rings = []
    for i, j in [(0, 1), (1, 2), (0, 2)]:
        for t in theta:
            rings.append(mu + r[i] * np.cos(t) * E[:, i] + r[j] * np.sin(t) * E[:, j])
            #            ring_ij(t) = mu + r_i cos(t) E[:, i] + r_j sin(t) E[:, j]
    return lam, E, r, np.array(tips), np.array(rings)
# ==================== ELLIPSOID END (1/4) ====================


class LoopingController(NonlinearController):
    """NonlinearController that flies the CSV trajectory start->end, then back end->start, forever.
    leg = 0 while going forward, 1 while coming back; the app watches it to clear the trail.
    Also stamps every sensor reading with sim time and queues it (self.sensor_queue) for the filter."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.sim_t = 0.0                          # [s] physics time since start
        self.sensor_queue = []                    # [(sensor_type, data, t)], emptied by the sim every frame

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

    # ---- sensor readings -> queue for the filter (the sim drains it every frame) ----
    def update_sensor(self, sensor_type, data):
        if not hasattr(self, "seen"): self.seen = set()
        if sensor_type not in self.seen:          # print each sensor's keys once
            print(sensor_type, "keys:", list(data.keys()), flush=True)
            self.seen.add(sensor_type)
        setattr(self, "last_" + sensor_type, data)  # self.last_IMU, self.last_GPS (HUD)
        # sim_t was already advanced for this physics step (update() runs before the sensors in Pegasus)
        self.sensor_queue.append((sensor_type, data, self.sim_t))

    def update(self, dt: float):
        self.sim_t += dt                          # sim clock for the sensor timestamps
        # Wrap time after a full round trip so the trajectory repeats forever
        if self.reveived_first_state and self.total_time + dt >= 2 * self.leg_time:
            self.total_time -= 2 * self.leg_time
            self.index = 0
        super().update(dt)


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
        config_multirotor1.sensors = [IMU(SENSORS[1]["IMU"]), GPS(SENSORS[1]["GPS"])]   # settings: sim_config.py
        self.spawn = {1: [0.0, -1.5, 8.0], 2: [2.3, -1.5, 8.0]}   # [m] drone id -> spawn position (also the filter prior)
        self.ctrl1 = LoopingController(
            trajectory_file=self.curr_dir + "/trajectories/pitch_relay_90_deg_1.csv",
            results_file=None,
            Ki=[0.5, 0.5, 0.5],
            Kr=[2.0, 2.0, 2.0])
        config_multirotor1.backends = [self.ctrl1]

        Multirotor(
            "/World/quadrotor1",
            ROBOTS['Iris'],
            1,
            self.spawn[1],
            Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(),
            config=config_multirotor1,
        )

        # Create the vehicle 2
        #Try to spawn the selected robot in the world to the specified namespace
        config_multirotor2 = MultirotorConfig()
        config_multirotor2.sensors = [IMU(SENSORS[2]["IMU"]), GPS(SENSORS[2]["GPS"])]   # settings: sim_config.py
        self.ctrl2 = LoopingController(
            trajectory_file=self.curr_dir + "/trajectories/pitch_relay_90_deg_2.csv",
            results_file=None,
            Ki=[0.5, 0.5, 0.5],
            Kr=[2.0, 2.0, 2.0])
        config_multirotor2.backends = [self.ctrl2]
        self.ctrls = {1: self.ctrl1, 2: self.ctrl2}                # drone id -> controller

        Multirotor(
            "/World/quadrotor2",
            ROBOTS['Iris'],
            2,
            self.spawn[2],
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

        # ==================== ELLIPSOID START (2/4): setup ====================
        # Covariance ellipsoid per filtered drone (points only: clear_points() leaves the trail lines alone)
        self.ell_ring_color = (1.0, 0.85, 0.0, 1.0)   # yellow ring points
        self.ell_tip_color = (1.0, 0.0, 1.0, 1.0)     # magenta axis tips
        self.ell_print_last = 0.0
        origin = (self.pg.latitude, self.pg.longitude, self.pg.altitude)   # GPS coords of the world origin
        self.kf_params, self.belief = {}, {}          # drone id -> noise model / current belief (the filter's only memory)
        filter_drones = FILTER.get("drones", list(self.ctrls))   # no "drones" in sim_config -> every spawned drone
        for d in filter_drones:
            self.kf_params[d] = skf.make_params(SENSORS[d]["IMU"], SENSORS[d]["GPS"], origin)
            self.belief[d] = skf.init_belief(FILTER["prior"], self.spawn[d], self.kf_params[d], t0=0.0)   # prior from sim_config
        print("[ELL] Kalman filter on drones", filter_drones, "| GPS origin", origin, flush=True)
        # ==================== ELLIPSOID END (2/4) ====================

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

    # ==================== ELLIPSOID START (3/4): draw every frame + 1 Hz check print ====================
    def update_filters(self):
        """Every reading since the last frame (one frame = several physics steps), in order:
        previous belief + reading -> new belief. Drones without a filter just get their queue emptied."""
        for d, ctrl in self.ctrls.items():
            queue, ctrl.sensor_queue = ctrl.sensor_queue, []
            if d not in self.belief:
                continue
            for sensor_type, data, t in queue:
                self.belief[d] = skf.step(self.belief[d], sensor_type, data, t, self.kf_params[d])

    def update_ellipsoid(self):
        self.update_filters()
        # 5. Draw: redraw every frame (per drone: 3 rings = xy, yz, xz principal planes + 6 axis tips)
        self.draw.clear_points()
        do_print = time.monotonic() - self.ell_print_last >= 1.0
        if do_print:
            self.ell_print_last = time.monotonic()
        for d in self.belief:
            mu, Sigma = skf.position_belief(self.belief[d])        # from noisy IMU + GPS only (+ prior)
            lam, E, r, tips, rings = ellipsoid_points(mu, Sigma, K_SIGMA)
            self.draw.draw_points([tuple(q) for q in rings], [self.ell_ring_color] * len(rings), [4] * len(rings))
            self.draw.draw_points([tuple(q) for q in tips], [self.ell_tip_color] * len(tips), [12] * len(tips))
            if do_print:
                self.print_ellipsoid(d, mu, Sigma, lam, E, r, tips)

    def print_ellipsoid(self, d, mu, Sigma, lam, E, r, tips):

        # Check print once per second: mu, lam, r, axes, tips.
        # The true position is used ONLY here, to show how far off the estimate is (err) and whether
        # Sigma is honest: nees = err^T Sigma^-1 err should be ~3 on average (3 dof), not >> 3.
        f = lambda a: np.array2string(np.asarray(a), precision=4, suppress_small=True)
        err = mu - np.array(self.ctrls[d].p, dtype=float)
        nees = err @ np.linalg.solve(Sigma, err)
        print("[ELL] drone %d  t = %.2f s  mu =" % (d, self.ctrls[d].sim_t), f(mu), "| lam =", f(lam), "| r =", f(r), flush=True)
        print("[ELL]   err vs truth =", f(err), "|err| = %.3f m   nees = %.2f" % (np.linalg.norm(err), nees), flush=True)
        for i in range(3):
            print("[ELL]   axis%d E[:,%d] = %s   tip+ = %s  tip- = %s   tip+ - mu = %s"
                  % (i, i, f(E[:, i]), f(tips[2*i]), f(tips[2*i+1]), f(tips[2*i] - mu)), flush=True)
    # ==================== ELLIPSOID END (3/4) ====================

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
            self.update_ellipsoid()   # ELLIPSOID (4/4): called once per frame, after the physics step
        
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