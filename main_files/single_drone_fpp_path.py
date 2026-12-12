#!/usr/bin/env python
"""
| File: single_drone_fpp_path.py
| One Iris in worlds/single_drone_test_world.usd flying the FPP path results/path_single_drone_test_world.npz
| (planning/plan_path.py). Position controller = sim_config.CONTROLLER["controller"] (nonlinear_controller / mpc),
| attitude loop = internal_controller.py. After the path ends (T) the reference holds the goal -> hover there.
| Draws the planned path (magenta) and the flown trail (blue). Prints [TRK] once per second:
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

from pegasus.simulator.params import ROBOTS  # noqa: E402
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig  # noqa: E402
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface  # noqa: E402

SIM_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))   # sim/ (this file is in sim/main_files/)
sys.path.insert(0, SIM_ROOT)
from internal_controller import InternalController  # noqa: E402
import sim_config  # noqa: E402

WORLD_NAME = "single_drone_test_world"
WORLD_USD = os.path.join(SIM_ROOT, "worlds", WORLD_NAME + ".usd")
PATH_NPZ = os.path.join(SIM_ROOT, "results", f"path_{WORLD_NAME}.npz")

PATH_COLOR = (1.0, 0.0, 1.0, 1.0)                  # magenta: planned path
TRAIL_COLOR = (31 / 255, 119 / 255, 180 / 255, 1)  # blue: flown path
LINE_WIDTH = 5
TRAIL_MIN_STEP = 0.02                              # [m] new trail segment once the drone moved this far


class FppPathController(InternalController):
    """InternalController whose trajectory is the FPP path npz (t, p, v, a, j) instead of a CSV.
    Rows become the 15-column CSV layout t, p, v, a, jerk, yaw (0), yaw_rate (0), time ascending."""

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
        start = self.path["p"][0]
        print(f"[TRK] controller = {sim_config.CONTROLLER['controller']} | path {PATH_NPZ} T = {self.path['t'][-1]:.1f} s, "
              f"start {start}, goal {self.path['p'][-1]}", flush=True)

        config = MultirotorConfig()
        self.ctrl = FppPathController(trajectory_file=PATH_NPZ, results_file=None, Ki=[0.5, 0.5, 0.5], Kr=[2.0, 2.0, 2.0])
        config.backends = [self.ctrl]
        Multirotor("/World/quadrotor1", ROBOTS["Iris"], 1, list(start),
                   Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(), config=config)

        self.pg.set_viewport_camera([20.0, -20.0, 20.0], [0.0, 0.0, 2.0])   # same view as mapping/view_path_boxes.py

        self.draw = _debug_draw.acquire_debug_draw_interface()
        self.draw.clear_lines()
        p = self.path["p"][::10]
        self.draw.draw_lines([tuple(q) for q in p[:-1]], [tuple(q) for q in p[1:]],
                             [PATH_COLOR] * (len(p) - 1), [LINE_WIDTH] * (len(p) - 1))
        self.trail_last = None
        self.print_next = 0.0

        self.world.reset()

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
            self.update_trail()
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
