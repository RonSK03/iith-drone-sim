#!/usr/bin/env python
"""
| File: single_drone_fpp_path.py
| One Iris in worlds/single_drone_test_world.usd flying the FPP path results/path_single_drone_test_world.npz
| (planning/plan_path.py). Position controller = sim_config.CONTROLLER["controller"] (nonlinear_controller / mpc),
| attitude loop = internal_controller.py. After the path ends (T) the reference holds the goal -> hover there.
| LOOP = True: after HOLD_AT_GOAL s of hovering at the goal, the drone is teleported back to the start (zero velocity,
| level), the controller clock / position controller state / trail are reset, and the path is flown again, forever.
| Draws the planned path (magenta), the free boxes it passes through (as in mapping/view_path_boxes.py), the transition
| points (yellow), start (green) / end (red), and the flown trail (blue).
| SHOW_ELLIPSOID = True: IMU + GPS on the drone, vanilla KF (estimators/simple_kalman_filter.py, sim_config SENSORS/FILTER)
| and its k-sigma position ellipsoid drawn every frame (as in single_drone_ellipse_test.py; [ELL] print 1 Hz).
| Display only: the controller still uses the true state. The filter restarts from the prior at every respawn. Prints [TRK] once per second:
| true position, |p - p_ref| over the last second, a_des, MPC solve time.
| Run (container):
|   cd /tmp && exec /isaac-sim/python.sh -B /isaac-sim/drone_ws/sim/main_files/single_drone_fpp_path.py \
|       --/app/livestream/publicEndpointAddress=$PUBLIC_IP --/app/livestream/port=49100
"""
import os
import sys

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True, "hide_ui": False, "width": 1280, "height": 720, "renderer": "RaytracedLighting"})
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
simulation_app.set_setting("/app/livestream/publicEndpointAddress", os.environ["PUBLIC_IP"])
simulation_app.set_setting("/app/livestream/port", 49100)
enable_extension("omni.services.livestream.nvcf")

import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.timeline  # noqa: E402
from omni.isaac.core.world import World  # noqa: E402
from isaacsim.core.utils.stage import open_stage  # noqa: E402
from isaacsim.util.debug_draw import _debug_draw  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402
from omni.isaac.dynamic_control import _dynamic_control  # noqa: E402

from pegasus.simulator.params import ROBOTS  # noqa: E402
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig  # noqa: E402
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface  # noqa: E402
from pegasus.simulator.logic.sensors import IMU, GPS  # noqa: E402

SIM_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))   # sim/ (this file is in sim/main_files/)
sys.path.insert(0, SIM_ROOT)
from internal_controller import InternalController  # noqa: E402
import sim_config  # noqa: E402
from estimators import simple_kalman_filter as skf  # noqa: E402

WORLD_NAME = "single_drone_test_world"
WORLD_USD = os.path.join(SIM_ROOT, "worlds", WORLD_NAME + ".usd")
PATH_NPZ = os.path.join(SIM_ROOT, "results", f"path_{WORLD_NAME}.npz")
MAP_NPZ = os.path.join(SIM_ROOT, "results", f"map_{WORLD_NAME}.npz")
sys.path.insert(0, os.path.join(SIM_ROOT, "mapping"))
import voxel_map as vm  # noqa: E402

PATH_COLOR = (1.0, 0.0, 1.0, 1.0)                  # magenta: planned path
TRAIL_COLOR = (31 / 255, 119 / 255, 180 / 255, 1)  # blue: flown path
LINE_WIDTH = 5
BOX_COLORS = [(0.12, 0.47, 0.71, 1), (1.0, 0.5, 0.05, 1), (0.17, 0.63, 0.17, 1), (0.84, 0.15, 0.16, 1), (0.58, 0.4, 0.74, 1),
              (0.55, 0.34, 0.29, 1), (0.89, 0.47, 0.76, 1), (0.5, 0.5, 0.5, 1), (0.74, 0.74, 0.13, 1), (0.09, 0.75, 0.81, 1)]
BOX_WIDTH = 3.0                                    # same look as mapping/view_path_boxes.py
JUNCTION_COLOR = (1.0, 1.0, 0.0, 1.0)              # yellow: transition points in the box overlaps
JUNCTION_SIZE = 25
TRAIL_MIN_STEP = 0.02                              # [m] new trail segment once the drone moved this far

LOOP = True                                        # respawn at the start after each run and fly the path again
SHOW_ELLIPSOID = True                              # KF covariance ellipsoid around the drone (sim_config ELLIPSOID k_sigma)
ELL_RING_COLOR = (1.0, 0.85, 0.0, 1.0)             # yellow ring points (as single_drone_ellipse_test.py)
ELL_TIP_COLOR = (1.0, 0.0, 1.0, 1.0)               # magenta axis tips
N_RING = 60                                        # points per ring

HOLD_AT_GOAL = 2.0                                 # [s] hover at the goal after T before respawning


def box_edges(l, u):
    """12 edges of box [l, u] as (start, end) point lists."""
    c = [np.array([x, y, z]) for x in (l[0], u[0]) for y in (l[1], u[1]) for z in (l[2], u[2])]
    pairs = [(i, j) for i in range(8) for j in range(i + 1, 8) if bin(i ^ j).count("1") == 1]  # differ in one coord
    return [tuple(c[i]) for i, _ in pairs], [tuple(c[j]) for _, j in pairs]


def ellipsoid_points(mu, Sigma, k, n=N_RING):
    """mu (3,) mean, Sigma (3,3) covariance, k sigma level -> lam, E, r, tips (6,3), rings (3n,3)
    (same as single_drone_ellipse_test.py)"""
    lam, E = np.linalg.eigh(Sigma)               # Sigma = E diag(lam) E^T, column E[:, i] = axis i
    r = k * np.sqrt(lam)                         # r_i = k * sqrt(lam_i)
    tips = []
    for i in range(3):
        tips.append(mu + r[i] * E[:, i])
        tips.append(mu - r[i] * E[:, i])
    theta = np.linspace(0.0, 2 * np.pi, n, endpoint=False)
    rings = []
    for i, j in [(0, 1), (1, 2), (0, 2)]:
        for t in theta:
            rings.append(mu + r[i] * np.cos(t) * E[:, i] + r[j] * np.sin(t) * E[:, j])
    return lam, E, r, np.array(tips), np.array(rings)


class FppPathController(InternalController):
    """InternalController whose trajectory is the FPP path npz (t, p, v, a, j) instead of a CSV.
    Rows become the 15-column CSV layout t, p, v, a, jerk, yaw (0), yaw_rate (0), time ascending.
    Also stamps every sensor reading with sim time and queues it (sensor_queue) for the filter."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.sim_t = 0.0                          # [s] physics time since start (never reset)
        self.sensor_queue = []                    # [(sensor_type, data, t)], emptied by the app every frame

    def update_sensor(self, sensor_type, data):
        self.sensor_queue.append((sensor_type, data, self.sim_t))   # update() already advanced sim_t this step

    def update(self, dt: float):
        self.sim_t += dt
        super().update(dt)

    def read_trajectory_from_csv(self, file_name: str):
        d = np.load(file_name)
        n = len(d["t"])
        return np.column_stack([d["t"], d["p"], d["v"], d["a"], d["j"], np.zeros(n), np.zeros(n)])


class PegasusApp:
    def __init__(self):
        self.timeline = omni.timeline.get_timeline_interface()

        # The world file is a whole saved stage (/physicsScene, /World/arena with lights, /World/obstacles):
        # open it as the sim stage, then let the Pegasus World use its physics scene.
        if not open_stage(WORLD_USD):
            raise RuntimeError(f"could not open {WORLD_USD}")
        for _ in range(10):
            simulation_app.update()

        self.pg = PegasusInterface()
        self.pg._world = World(**self.pg._world_settings)
        self.world = self.pg.world

        self.path = np.load(PATH_NPZ)
        self.box_L, self.box_U, _ = vm.load_map(MAP_NPZ)
        start = self.path["p"][0]
        print(f"[TRK] controller = {sim_config.CONTROLLER['controller']} | path {PATH_NPZ} T = {self.path['t'][-1]:.1f} s, "
              f"start {start}, goal {self.path['p'][-1]}", flush=True)

        config = MultirotorConfig()
        if SHOW_ELLIPSOID:
            config.sensors = [IMU(sim_config.SENSORS[1]["IMU"]), GPS(sim_config.SENSORS[1]["GPS"])]
        self.ctrl = FppPathController(trajectory_file=PATH_NPZ, results_file=None, Ki=[0.5, 0.5, 0.5], Kr=[2.0, 2.0, 2.0])
        config.backends = [self.ctrl]
        self.drone_prefix = "/World/quadrotor1"
        self.start = np.array(start, dtype=float)
        self.T = float(self.path["t"][-1])
        self.lap = 1
        Multirotor(self.drone_prefix, ROBOTS["Iris"], 1, list(start),
                   Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(), config=config)

        self.pg.set_viewport_camera([20.0, -20.0, 20.0], [0.0, 0.0, 2.0])   # same view as mapping/view_path_boxes.py

        self.draw = _debug_draw.acquire_debug_draw_interface()
        self.draw_path()
        self.trail_last = None
        self.print_next = 0.0
        self.respawn_pending = False

        self.belief = None
        if SHOW_ELLIPSOID:
            origin = (self.pg.latitude, self.pg.longitude, self.pg.altitude)   # GPS coords of the world origin
            self.kf_params = skf.make_params(sim_config.SENSORS[1]["IMU"], sim_config.SENSORS[1]["GPS"], origin)
            self.belief = skf.init_belief(sim_config.FILTER["prior"], self.start, self.kf_params, t0=0.0)
            self.ell_print_next = 0.0
            print(f"[ELL] Kalman filter on, k_sigma {sim_config.ELLIPSOID['k_sigma']}", flush=True)

        self.world.reset()

    def draw_path(self):
        """Clear all debug lines/points (old trail too), draw the path boxes, the planned path,
        the transition points and start / end."""
        self.draw.clear_lines()
        self.draw.clear_points()
        for n, k in enumerate(self.path["box_ids"]):
            s, e = box_edges(self.box_L[k], self.box_U[k])
            self.draw.draw_lines(s, e, [BOX_COLORS[n % len(BOX_COLORS)]] * len(s), [BOX_WIDTH] * len(s))
        p = self.path["p"][::10]
        self.draw.draw_lines([tuple(q) for q in p[:-1]], [tuple(q) for q in p[1:]],
                             [PATH_COLOR] * (len(p) - 1), [LINE_WIDTH] * (len(p) - 1))
        self.draw_markers()

    def draw_markers(self):
        """Transition points + start / end (points; redrawn after every clear_points)."""
        j = self.path["junctions"]
        if len(j):
            self.draw.draw_points([tuple(q) for q in j], [JUNCTION_COLOR] * len(j), [JUNCTION_SIZE] * len(j))
        p = self.path["p"]
        self.draw.draw_points([tuple(p[0]), tuple(p[-1])], [(0, 1, 0, 1), (1, 0, 0, 1)], [20, 20])  # start green, end red

    def update_ellipsoid(self):
        """Run every queued IMU/GPS reading through the KF, then redraw markers + ellipsoid (points)."""
        queue, self.ctrl.sensor_queue = self.ctrl.sensor_queue, []
        if self.belief is None:
            return
        for sensor_type, data, t in queue:
            self.belief = skf.step(self.belief, sensor_type, data, t, self.kf_params)
        mu, Sigma = skf.position_belief(self.belief)
        lam, E, r, tips, rings = ellipsoid_points(mu, Sigma, sim_config.ELLIPSOID["k_sigma"])
        self.draw.clear_points()
        self.draw_markers()
        self.draw.draw_points([tuple(q) for q in rings], [ELL_RING_COLOR] * len(rings), [4] * len(rings))
        self.draw.draw_points([tuple(q) for q in tips], [ELL_TIP_COLOR] * len(tips), [12] * len(tips))
        if self.ctrl.sim_t >= self.ell_print_next:
            self.ell_print_next = self.ctrl.sim_t + 1.0
            err = mu - np.array(self.ctrl.p, dtype=float)
            nees = err @ np.linalg.solve(Sigma, err)
            print(f"[ELL] t = {self.ctrl.total_time:6.2f} s  mu = {np.round(mu, 2)}  |err| {np.linalg.norm(err):.3f} m  "
                  f"nees {nees:.2f}  r = {np.round(r, 3)}", flush=True)

    def teleport_to_start(self):
        """Put the drone at the path start, level, at rest."""
        dc = _dynamic_control.acquire_dynamic_control_interface()
        body = dc.get_rigid_body(self.drone_prefix + "/body")
        dc.set_rigid_body_pose(body, _dynamic_control.Transform(tuple(self.start), (0.0, 0.0, 0.0, 1.0)))
        dc.set_rigid_body_linear_velocity(body, (0.0, 0.0, 0.0))
        dc.set_rigid_body_angular_velocity(body, (0.0, 0.0, 0.0))

    def respawn(self):
        """Second half of the respawn, one rendered frame after the first teleport: the controller state has
        caught up with the new pose by then (on the teleport frame it still reads the old goal position, which
        made the MPC kick at full accel for one solve). Teleport again (removes the few ms of drift) and restart
        the reference from t = 0."""
        self.teleport_to_start()
        self.ctrl.reset_statistics()                    # total_time 0, index 0, error lists cleared
        pc = self.ctrl.position_controller              # forget the old run's controller memory
        if hasattr(pc, "int"):                          # PID integral (nonlinear_controller)
            pc.int = np.zeros(3)
        if hasattr(pc, "solved_once"):                  # MPC: held a_des / u_prev, force a solve next step
            pc.a_des = np.zeros(3)
            pc.solved_once = False

        if self.belief is not None:                     # filter restarts from the prior at the start point
            self.ctrl.sensor_queue = []
            self.belief = skf.init_belief(sim_config.FILTER["prior"], self.start, self.kf_params, t0=self.ctrl.sim_t)

        self.draw_path()
        self.trail_last = None
        self.print_next = 0.0
        self.lap += 1
        print(f"[TRK] respawn at start {self.start} -> lap {self.lap}", flush=True)

    def update_trail(self):
        if not self.ctrl.reveived_first_state:
            return
        q = np.array(self.ctrl.p, dtype=float)
        if self.trail_last is None:
            self.trail_last = q
        elif np.linalg.norm(q - self.trail_last) >= TRAIL_MIN_STEP:
            self.draw.draw_lines([tuple(self.trail_last)], [tuple(q)], [TRAIL_COLOR], [LINE_WIDTH])
            self.trail_last = q

    def print_tracking(self):
        t = self.ctrl.total_time
        if t < self.print_next or not self.ctrl.position_error_over_time:
            return
        self.print_next = t + 1.0
        ep = np.linalg.norm(np.array(self.ctrl.position_error_over_time[-250:]), axis=1)   # last 1 s at 250 Hz
        pc = self.ctrl.position_controller
        solve = getattr(pc, "last_solve_time", None)
        print(f"[TRK] t = {t:6.2f} s  p = {np.round(self.ctrl.p, 2)}  |p - p_ref| last 1 s: mean {ep.mean():.3f} "
              f"max {ep.max():.3f} m  a_des = {np.round(getattr(pc, 'a_des', np.full(3, np.nan)), 2)}"
              + (f"  solve {1e3 * solve:.1f} ms" if solve else ""), flush=True)

    def run(self):
        self.timeline.play()
        while simulation_app.is_running():
            self.world.step(render=True)
            if self.respawn_pending:
                self.respawn()
                self.respawn_pending = False
            elif LOOP and self.ctrl.total_time >= self.T + HOLD_AT_GOAL:
                self.teleport_to_start()
                self.respawn_pending = True
            self.update_trail()
            self.update_ellipsoid()
            self.print_tracking()
        carb.log_warn("PegasusApp Simulation App is closing.")
        self.timeline.stop()
        simulation_app.close()


def main():
    PegasusApp().run()


if __name__ == "__main__":
    try:
        main()
    except Exception:
        import traceback
        traceback.print_exc()   # print before close(): Kit exits the process and the traceback would be lost
        sys.stdout.flush(); sys.stderr.flush()
        simulation_app.close()
