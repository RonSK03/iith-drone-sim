#!/usr/bin/env python
"""
| File: main.py
| The one entry point. What runs is set in sim_config.py:
|   RUN        world, planner, viewer flags (show_path / show_path_boxes / show_all_boxes / show_all_sets), drone flags
|              (run_drone / show_ellipse_points / show_ellipse_translucent / show_trail / loop)
|   TRAJECTORY start / end point,  PLANNING  T / alpha / dt,  IRIS / GCS,  MAPPING padding,
|   CONTROLLER / MPC position controller,  SENSORS / FILTER / ELLIPSOID  KF + ellipsoid
| Pipeline:
|   1. open worlds/<world>.usd
|   2. map:  results/map_<world>.npz, built from the open stage only if it does not exist (mapping/build_map.py)
|   3. plan -> results/path_<world>.npz, re-planned every run
|      planner "gcs": IRIS sets results/iris_<world>.npz (mapping/iris_sets.py, grown if missing / out of date)
|                     -> GCS (planning/plan_gcs.py)
|      planner "fpp": free boxes of the map -> fastpathplanning (planning/plan_path.py)
|   4. view: draw the switched-on layers (viewer/draw.py)
|   5. drone (run_drone): Iris at the path start flies the path (drone/fpp_drone.py), KF ellipsoid / trail / loop.
|      Control uses SENSORS ONLY: KF mean (IMU + GPS) for p, v; IMU orientation + gyro for attitude.
|      True state = scoring / display only ([TRK] error, [ELL] NEES, trail).
|      run_drone False -> view only, physics not played.
| Prints: [MAP] / [PLAN] while building, [TRK] tracking 1 Hz, [ELL] filter 1 Hz.
| Run (container):
|   cd /tmp && exec /isaac-sim/python.sh -B /isaac-sim/drone_ws/sim/main.py \
|       --/app/livestream/publicEndpointAddress=$PUBLIC_IP --/app/livestream/port=49100
"""
import os
import sys

SIM_ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [SIM_ROOT, os.path.join(SIM_ROOT, "mapping"), os.path.join(SIM_ROOT, "planning")]
import sim_config  # noqa: E402

PLANNERS = ("gcs", "fpp")


def check_run(run):
    """Stop before Isaac starts if the RUN flags do not fit together."""
    errors = []
    world_usd = os.path.join(SIM_ROOT, "worlds", f"{run['world']}.usd")
    if run["world"] not in sim_config.WORLDS:
        errors.append(f"world {run['world']!r} has no entry in sim_config.WORLDS (region, camera)")
    if not os.path.exists(world_usd):
        errors.append(f"world file {world_usd} not found")
    if run["planner"] is not None and run["planner"] not in PLANNERS:
        errors.append(f"planner {run['planner']!r} unknown (use one of {PLANNERS} or None)")
    if run["planner"] is None:
        for k in ("show_path", "show_path_boxes", "show_both_paths", "run_drone"):
            if run[k]:
                errors.append(f"{k} needs a planner (planner is None)")
    if run["show_both_paths"] and not (run["show_path"] or run["show_path_boxes"]):
        errors.append("show_both_paths needs show_path")
    if not run["run_drone"]:
        for k in ("show_ellipse_points", "show_ellipse_translucent", "show_trail", "loop"):
            if run[k]:
                errors.append(f"{k} needs run_drone")
    if errors:
        raise SystemExit("[RUN] sim_config.RUN:\n  " + "\n  ".join(errors))
    return world_usd


RUN = sim_config.RUN
WORLD_USD = check_run(RUN)

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": True, "hide_ui": False, "width": 1280, "height": 720, "renderer": "RaytracedLighting"})
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
simulation_app.set_setting("/app/livestream/publicEndpointAddress", os.environ["PUBLIC_IP"])
simulation_app.set_setting("/app/livestream/port", 49100)
enable_extension("omni.services.livestream.nvcf")

import carb  # noqa: E402
import numpy as np  # noqa: E402
from isaacsim.core.utils.stage import open_stage  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402

import voxel_map as vm  # noqa: E402
from viewer.draw import Overlay, TranslucentEllipsoid, box_edges, ellipsoid_points  # noqa: E402


class App:
    def __init__(self):
        world = RUN["world"]
        print(f"[RUN] {RUN}", flush=True)

        # 1. World: the file is a whole saved stage (/physicsScene, /World/arena with lights, /World/obstacles).
        if not open_stage(WORLD_USD):
            raise RuntimeError(f"could not open {WORLD_USD}")
        for _ in range(10):                       # let the stage + viewport settle
            simulation_app.update()

        # 2. Map (scan the open stage only if there is no saved map; no drone in the stage yet)
        map_npz = os.path.join(SIM_ROOT, "results", f"map_{world}.npz")
        if not os.path.exists(map_npz):
            print(f"[MAP] {map_npz} missing -> building it", flush=True)
            import build_map
            build_map.build(world)
        L, U, meta = vm.load_map(map_npz)
        print(f"[MAP] {map_npz}: {len(L)} boxes, padding {meta['padding']}", flush=True)

        # 3. Plan
        path, path_npz, other_paths = None, None, {}
        if RUN["planner"] is not None:
            path_npz = self.plan(RUN["planner"])
            path = np.load(path_npz)
            if RUN["show_both_paths"]:             # view only: own file, the drone flies path_npz
                for other in PLANNERS:
                    if other != RUN["planner"]:
                        other_paths[other] = np.load(self.plan(other, f"path_{world}_{other}"))
                print(f"[VIEW] paths shown: {[RUN['planner'], *other_paths]}", flush=True)

        # 5. Drone (before drawing: Pegasus World, then spawn, then draw, then reset)
        self.drone = None
        if RUN["run_drone"]:
            from omni.isaac.core.world import World
            from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
            from drone.fpp_drone import FppDrone
            self.pg = PegasusInterface()
            self.pg._world = World(**self.pg._world_settings)   # use the world file's physics scene
            self.world = self.pg.world
            self.drone = FppDrone(path_npz, (self.pg.latitude, self.pg.longitude, self.pg.altitude))
            print(f"[TRK] controller = {sim_config.CONTROLLER['controller']} | path {path_npz} T = {self.drone.T:.1f} s, "
                  f"start {path['p'][0]}, goal {path['p'][-1]}", flush=True)
            print("[TRK] control state = KF mean (p, v) + IMU attitude / gyro; true state only for scoring", flush=True)
            if RUN["show_ellipse_points"] or RUN["show_ellipse_translucent"]:
                print(f"[ELL] drawing KF ellipsoid, k_sigma {sim_config.ELLIPSOID['k_sigma']}: "
                      f"points {RUN['show_ellipse_points']}, translucent {RUN['show_ellipse_translucent']}", flush=True)

        cam = sim_config.WORLDS[world]["camera"]
        set_camera_view(eye=np.array(cam["eye"]), target=np.array(cam["target"]))

        # 4. View
        boxes = [box_edges(l, u) for l, u in zip(L, U)]
        sets, seeds = [], []
        if RUN["show_all_sets"] or RUN["planner"] == "gcs" or "gcs" in other_paths:
            import iris_sets
            from viewer.sets_view import SetFaces, set_edges
            iris, iris_seeds = iris_sets.load_or_build(world)
            sets = set_edges(iris)
        if RUN["show_all_sets"]:
            seeds = iris_seeds
            if sim_config.IRIS_VIEW["opacity"] > 0:
                SetFaces(iris, range(len(iris)), sim_config.IRIS_VIEW["opacity"])
            print(f"[VIEW] {len(iris)} IRIS sets shown", flush=True)
        self.overlay = Overlay({"gcs": sets, "fpp": boxes}, path, RUN["show_path"], RUN["show_path_boxes"],
                               (boxes if RUN["show_all_boxes"] else []) + (sets if RUN["show_all_sets"] else []), seeds,
                               RUN["planner"], other_paths)
        self.overlay.draw_static()
        if RUN["show_path_boxes"]:
            print(f"[VIEW] path boxes shown: { {n: [int(k) for k in p['box_ids']] for n, p in self.overlay.paths()} }", flush=True)
        self.shell = None
        if self.drone is not None and RUN["show_ellipse_translucent"]:
            ell = sim_config.ELLIPSOID
            self.shell = TranslucentEllipsoid(ell["translucent_color"], ell["translucent_opacity"])
        self.ell_print_next = 0.0
        self.respawn_pending = False

        if self.drone is not None:
            self.world.reset()

    @staticmethod
    def plan(planner, name=None):
        """Run one planner with the sim_config settings -> its path npz (results/<name>.npz, default path_<world>)."""
        if planner == "gcs":
            import plan_gcs as module
        else:
            import plan_path as module
        P, TR = sim_config.PLANNING, sim_config.TRAJECTORY
        return module.plan(RUN["world"], TR["start_point"], TR["end_point"], P["T"], P["alpha"], P["dt"], name)

    def update_ellipsoid(self):
        """Draw the controller's own KF estimate; [ELL] compares it with the true position (scoring)."""
        if not self.drone.has_state:
            return
        mu, Sigma = self.drone.position_belief()
        lam, E, r, tips, rings = ellipsoid_points(mu, Sigma, sim_config.ELLIPSOID["k_sigma"])
        if RUN["show_ellipse_points"]:
            self.overlay.draw_ellipsoid_points(tips, rings)
        if self.shell is not None:
            self.shell.update(tips)
        ctrl = self.drone.ctrl
        if ctrl.sim_t >= self.ell_print_next:
            self.ell_print_next = ctrl.sim_t + 1.0
            err = mu - self.drone.p_true
            nees = err @ np.linalg.solve(Sigma, err)
            print(f"[ELL] t = {ctrl.total_time:6.2f} s  mu = {np.round(mu, 2)}  |err| {np.linalg.norm(err):.3f} m  "
                  f"nees {nees:.2f}  r = {np.round(r, 3)}", flush=True)

    def run(self):
        if self.drone is None:
            print("[RUN] view only (run_drone False), physics not played; stop the process to quit.", flush=True)
            while simulation_app.is_running():
                simulation_app.update()
            simulation_app.close()
            return

        import omni.timeline
        timeline = omni.timeline.get_timeline_interface()
        timeline.play()
        while simulation_app.is_running():
            self.world.step(render=True)
            if self.respawn_pending:
                self.drone.respawn()
                self.overlay.draw_static()        # clears the old trail
                self.respawn_pending = False
            elif RUN["loop"] and self.drone.run_done():
                self.drone.teleport_to_start()
                self.respawn_pending = True
            if RUN["show_trail"] and self.drone.has_state:
                self.overlay.update_trail(self.drone.p_true)   # flown path = where the drone really went (display)
            if RUN["show_ellipse_points"] or RUN["show_ellipse_translucent"]:
                self.update_ellipsoid()
            self.drone.print_tracking()
        carb.log_warn("main.py: simulation app is closing.")
        timeline.stop()
        simulation_app.close()


def main():
    App().run()


if __name__ == "__main__":
    try:
        main()
    except Exception:
        import traceback
        traceback.print_exc()   # print before close(): Kit exits the process and the traceback would be lost
        sys.stdout.flush(); sys.stderr.flush()
        simulation_app.close()
