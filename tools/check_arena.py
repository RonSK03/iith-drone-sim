"""Checks for the arena world (headless, no drones, no livestream).

  1. obstacle count under /World/obstacles == len(config.OBSTACLES)
  2. every obstacle body has CollisionAPI and no RigidBodyAPI
  3. layout rules: >= MIN_GAP m surface-to-surface between pillars, from the drone start, and from the walls
  4. room: floor + 4 walls are colliders without rigid body
  5. play 5 s of sim time -> no obstacle moved. Control: a dynamic cube dropped at (0,0,3) MUST move
     (proves the pose readout sees physics) and must come to rest on the floor (proves the floor collides).
Outputs (sim/results/): arena_topdown.png (from config only), arena_3d.png (viewport screenshot).
Run in the container:  /isaac-sim/python.sh tools/check_arena.py
"""
import sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "width": 1280, "height": 720})

import importlib.util
import math
from itertools import combinations
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
from pxr import Usd, UsdPhysics

SIM = Path("/isaac-sim/drone_ws/sim")
sys.path.insert(0, str(SIM))
_s = importlib.util.spec_from_file_location("simconfig", SIM / "config.py")  # plain 'import config' hits cv2's config
config = importlib.util.module_from_spec(_s); _s.loader.exec_module(config)

from omni.isaac.core.world import World  # noqa: E402
from isaacsim.core.api.objects import DynamicCuboid  # noqa: E402
from isaacsim.core.prims import SingleXFormPrim  # noqa: E402
from isaacsim.core.utils.stage import get_current_stage  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport  # noqa: E402
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface  # noqa: E402
from world import OBSTACLE_ROOT, ROOM_ROOT, build_world  # noqa: E402

OUT = SIM / "results"
MIN_GAP = 1.5
results = []


def check(name, ok, detail=""):
    results.append(ok)
    print(f"[check_arena] {'PASS' if ok else 'FAIL'}  {name}  {detail}", flush=True)


# ---------- layout rules, from config alone (footprints in xy) ----------
def footprint(ob):
    """('box', cx, cy, half_x, half_y) or ('cyl', cx, cy, r)."""
    if ob["type"] == "box":
        return ("box", ob["center"][0], ob["center"][1], ob["size"][0] / 2, ob["size"][1] / 2)
    return ("cyl", ob["center"][0], ob["center"][1], ob["size"]["radius"])


def point_dist(fp, x, y):
    """Distance from point (x,y) to the footprint surface (0 if inside)."""
    if fp[0] == "box":
        dx = max(0.0, abs(x - fp[1]) - fp[3]); dy = max(0.0, abs(y - fp[2]) - fp[4])
        return math.hypot(dx, dy)
    return max(0.0, math.hypot(x - fp[1], y - fp[2]) - fp[3])


def gap(a, b):
    """Surface-to-surface distance between two footprints (exact for box/box, cyl/cyl, box/cyl)."""
    if a[0] == "cyl" and b[0] == "cyl":
        return max(0.0, math.hypot(a[1] - b[1], a[2] - b[2]) - a[3] - b[3])
    if a[0] == "box" and b[0] == "box":
        dx = max(0.0, abs(a[1] - b[1]) - a[3] - b[3]); dy = max(0.0, abs(a[2] - b[2]) - a[4] - b[4])
        return math.hypot(dx, dy)
    box, cyl = (a, b) if a[0] == "box" else (b, a)
    return max(0.0, point_dist(box, cyl[1], cyl[2]) - cyl[3])


fps = [footprint(o) for o in config.OBSTACLES]
start = config.ARENA_DRONES[0]["start_pos"]
min_gap = min(gap(a, b) for a, b in combinations(fps, 2))
min_start = min(point_dist(f, start[0], start[1]) for f in fps)
check("pillar spacing", min_gap >= MIN_GAP, f"min surface gap {min_gap:.2f} m (>= {MIN_GAP})")
check("start clearance", min_start >= MIN_GAP, f"nearest pillar {min_start:.2f} m from start (>= {MIN_GAP})")
hx, hy = config.ARENA["size"][0] / 2, config.ARENA["size"][1] / 2


def wall_dist(fp):
    """Distance from the footprint surface to the nearest wall (inner face at |x|=hx, |y|=hy)."""
    ex, ey = (fp[3], fp[4]) if fp[0] == "box" else (fp[3], fp[3])
    return min(hx - abs(fp[1]) - ex, hy - abs(fp[2]) - ey)


min_wall = min(wall_dist(f) for f in fps)
check("wall clearance", min_wall >= MIN_GAP, f"nearest pillar {min_wall:.2f} m from a wall (>= {MIN_GAP})")

# ---------- build the world exactly as run_sim.py does ----------
pg = PegasusInterface()
pg._world = World(**pg._world_settings)
world = pg.world
build_world(config)
control = DynamicCuboid("/World/check_control_cube", name="control", position=np.array([0.0, 0.0, 3.0]),
                        size=0.2, color=np.array([1.0, 0.0, 0.0]))
world.reset()

stage = get_current_stage()
obstacles = list(stage.GetPrimAtPath(OBSTACLE_ROOT).GetChildren())
check("obstacle count", len(obstacles) == len(config.OBSTACLES), f"{len(obstacles)} prims vs {len(config.OBSTACLES)} in config")

bodies = [stage.GetPrimAtPath(f"{o.GetPath()}/body") for o in obstacles]
bad = [str(b.GetPath()) for b in bodies
       if not (b.IsValid() and b.HasAPI(UsdPhysics.CollisionAPI) and not b.HasAPI(UsdPhysics.RigidBodyAPI))]
# nothing anywhere under /World/obstacles may be a rigid body (bands included)
rigid = [str(p.GetPath()) for o in obstacles for p in Usd.PrimRange(o) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
check("collider, no rigid body", not bad and not rigid, f"bad={bad} rigid={rigid}")
room = ["floor"] + (["wall_north", "wall_south", "wall_east", "wall_west"] if config.ARENA["walls"] else [])
room_bad = [n for n in room if not (stage.GetPrimAtPath(f"{ROOM_ROOT}/{n}").IsValid()
            and stage.GetPrimAtPath(f"{ROOM_ROOT}/{n}").HasAPI(UsdPhysics.CollisionAPI)
            and not stage.GetPrimAtPath(f"{ROOM_ROOT}/{n}").HasAPI(UsdPhysics.RigidBodyAPI))]
check("room: floor + walls are static colliders", not room_bad, f"{len(room)} prims, bad={room_bad}")

# ---------- play 5 s ----------
prims = [SingleXFormPrim(str(b.GetPath())) for b in bodies]
ctrl = SingleXFormPrim("/World/check_control_cube")
before = [p.get_world_pose() for p in prims]
ctrl_before = ctrl.get_world_pose()[0]
world.play()
while world.current_time < 5.0:
    world.step(render=False)
after = [p.get_world_pose() for p in prims]
ctrl_after = ctrl.get_world_pose()[0]
dpos = max(np.linalg.norm(a[0] - b[0]) for a, b in zip(after, before))
dquat = max(np.linalg.norm(a[1] - b[1]) for a, b in zip(after, before))
check("obstacles static over 5 s", dpos < 1e-6 and dquat < 1e-6,
      f"sim t={world.current_time:.2f} s, max |dpos|={dpos:.1e} m, max |dquat|={dquat:.1e}")
check("control cube fell and rests on floor", ctrl_before[2] - ctrl_after[2] > 2.0 and abs(ctrl_after[2] - 0.1) < 0.05,
      f"z {ctrl_before[2]:.2f} -> {ctrl_after[2]:.3f} m (expect ~0.10)")

# ---------- 3D screenshot (control cube removed first) ----------
world.stop()
stage.RemovePrim("/World/check_control_cube")
OUT.mkdir(exist_ok=True)
set_camera_view(eye=[10.0, -10.0, 10.0], target=[0.0, 0.0, 0.0])
for _ in range(60):  # let the renderer settle (materials, lighting)
    app.update()
capture_viewport_to_file(get_active_viewport(), str(OUT / "arena_3d.png"))
for _ in range(10):
    app.update()

# ---------- top-down plot from config ----------
fig, ax = plt.subplots(figsize=(7, 7))
t = config.ARENA["wall_thickness"]
if config.ARENA["walls"]:  # walls drawn to scale, just outside the floor area
    for x, y, w, h in [(-hx - t, hy, 2 * hx + 2 * t, t), (-hx - t, -hy - t, 2 * hx + 2 * t, t),
                       (hx, -hy, t, 2 * hy), (-hx - t, -hy, t, 2 * hy)]:
        ax.add_patch(Rectangle((x, y), w, h, fc="0.6", ec="k"))
else:
    ax.add_patch(Rectangle((-hx, -hy), 2 * hx, 2 * hy, fill=False, ls="--", ec="k"))
for i, (ob, fp) in enumerate(zip(config.OBSTACLES, fps)):
    if fp[0] == "box":
        ax.add_patch(Rectangle((fp[1] - fp[3], fp[2] - fp[4]), 2 * fp[3], 2 * fp[4], fc=ob["color"], ec="k"))
    else:
        ax.add_patch(Circle((fp[1], fp[2]), fp[3], fc=ob["color"], ec="k"))
    ax.annotate(f"{i}", (fp[1], fp[2]), xytext=(0, 12), textcoords="offset points", ha="center", fontsize=8)
ax.add_patch(Circle((start[0], start[1]), MIN_GAP, fill=False, ls=":", ec="green"))
ax.plot(start[0], start[1], marker="*", ms=16, color="green", mec="k", ls="none", label="drone start")
ax.plot([], [], "s", color=config._BOX["color"], mec="k", label="box 0.6x0.6x2.5 m")
ax.plot([], [], "o", color=config._CYL["color"], mec="k", label="cylinder r0.3 h2.5 m")
ax.plot([], [], ":", color="green", label=f"{MIN_GAP} m clearance")
ax.set_xlim(-hx - 0.5, hx + 0.5); ax.set_ylim(-hy - 0.5, hy + 0.5); ax.set_aspect("equal")
ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.grid(alpha=0.3)
ax.set_title(f"Arena {config.ARENA['size'][0]}x{config.ARENA['size'][1]} m, {len(fps)} pillars "
             f"(min gap {min_gap:.2f} m, start {min_start:.2f} m, wall {min_wall:.2f} m)", fontsize=9)
ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.09), ncol=4, fontsize=8)
fig.tight_layout(); fig.savefig(OUT / "arena_topdown.png", dpi=130)

print(f"[check_arena] {sum(results)}/{len(results)} checks passed -> {'ALL PASS' if all(results) else 'FAILURES'}", flush=True)
app.close()
