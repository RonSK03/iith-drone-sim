"""Arena world: room (floor slab + 4 walls) + static pillar obstacles, all taken from config. Import only after SimulationApp has started."""
import numpy as np
from pxr import Gf, UsdGeom, UsdLux

from isaacsim.core.api.objects import FixedCuboid, FixedCylinder, VisualCuboid
from isaacsim.core.utils.stage import get_current_stage

OBSTACLE_ROOT = "/World/obstacles"
ROOM_ROOT = "/World/arena"   # floor, walls, lights
BANDS = 5           # box pillars are split into 5 equal bands: body, white, body, white, body
BAND_PAD = 0.005    # white bands are 5 mm wider per side than the body so they show through it


def build_world(cfg):
    """Build the room (floor slab, optional walls, lights), then spawn every cfg.OBSTACLES entry as a static collider.

    Each obstacle is an Xform /World/obstacles/obs_NN holding one collider prim "body"
    (FixedCuboid / FixedCylinder = CollisionAPI, no RigidBodyAPI) plus, for boxes, visual-only bands.
    Returns the list of obstacle Xform paths.
    """
    stage = get_current_stage()
    _add_room(stage, cfg.ARENA)
    UsdGeom.Xform.Define(stage, OBSTACLE_ROOT)
    paths = []
    for i, ob in enumerate(cfg.OBSTACLES):
        root = f"{OBSTACLE_ROOT}/obs_{i:02d}"
        UsdGeom.Xform.Define(stage, root)
        center = np.array(ob["center"], dtype=float)
        color = np.array(ob["color"], dtype=float)
        if ob["type"] == "box":
            size = np.array(ob["size"], dtype=float)
            # FixedCuboid's size is one edge length -> unit cube scaled to [sx, sy, sz]
            FixedCuboid(f"{root}/body", name=f"obs_{i:02d}", position=center, size=1.0, scale=size, color=color)
            if "band_color" in ob:
                _add_bands(root, center, size, np.array(ob["band_color"], dtype=float))
        elif ob["type"] == "cylinder":
            FixedCylinder(f"{root}/body", name=f"obs_{i:02d}", position=center,
                          radius=ob["size"]["radius"], height=ob["size"]["height"], color=color)
        else:
            raise ValueError(f"OBSTACLES[{i}]: unknown type {ob['type']!r}")
        paths.append(root)
    return paths


def _add_bands(root, center, size, color):
    """White bands 2 and 4 of 5 on a box pillar: visual only (VisualCuboid has no collider)."""
    band_h = size[2] / BANDS
    z0 = center[2] - size[2] / 2
    for k in (1, 3):
        pos = [center[0], center[1], z0 + (k + 0.5) * band_h]
        scale = [size[0] + 2 * BAND_PAD, size[1] + 2 * BAND_PAD, band_h]
        VisualCuboid(f"{root}/band_{k}", position=np.array(pos), size=1.0, scale=np.array(scale), color=color)


def _add_room(stage, arena):
    """Floor slab (top at z=0), 4 walls if arena["walls"], and a sun + ambient light. All static colliders."""
    UsdGeom.Xform.Define(stage, ROOM_ROOT)
    sx, sy = arena["size"]
    t, h = arena["wall_thickness"], arena["wall_height"]
    grey = np.array([0.55, 0.55, 0.55])
    # Floor covers the room and the wall footprint, 0.1 m thick
    FixedCuboid(f"{ROOM_ROOT}/floor", name="floor", position=np.array([0.0, 0.0, -0.05]),
                size=1.0, scale=np.array([sx + 2 * t, sy + 2 * t, 0.1]), color=grey)
    if arena["walls"]:
        hx, hy = sx / 2, sy / 2
        walls = {  # name: (center, scale); walls sit just outside the [-hx, hx] x [-hy, hy] floor area
            "north": ([0, hy + t / 2, h / 2], [sx + 2 * t, t, h]),
            "south": ([0, -hy - t / 2, h / 2], [sx + 2 * t, t, h]),
            "east": ([hx + t / 2, 0, h / 2], [t, sy, h]),
            "west": ([-hx - t / 2, 0, h / 2], [t, sy, h]),
        }
        for name, (pos, scale) in walls.items():
            FixedCuboid(f"{ROOM_ROOT}/wall_{name}", name=f"wall_{name}", position=np.array(pos, dtype=float),
                        size=1.0, scale=np.array(scale, dtype=float), color=np.array([0.85, 0.85, 0.82]))
    # An empty stage has no lights: angled sun (for shadows) + dome (soft ambient fill)
    sun = UsdLux.DistantLight.Define(stage, f"{ROOM_ROOT}/sun")
    sun.CreateIntensityAttr(1200)
    UsdGeom.Xformable(sun.GetPrim()).AddRotateXYZOp().Set(Gf.Vec3f(-40.0, 25.0, 0.0))
    UsdLux.DomeLight.Define(stage, f"{ROOM_ROOT}/ambient").CreateIntensityAttr(250)
