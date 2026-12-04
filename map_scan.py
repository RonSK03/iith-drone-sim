"""Scan the stage for colliders (first step of the box map for the FPP/GCS planner).

Import only after SimulationApp has started (needs pxr).
"""
from pxr import Usd, UsdGeom, UsdPhysics


def scan_obstacles(stage, region):
    """Return (obstacles, n_empty) for every collider whose world AABB overlaps region.

    region: {"min": [x, y, z], "max": [x, y, z]} in world coordinates.
    obstacles: list of (prim_path, min_xyz, max_xyz).
    n_empty: colliders skipped because their bounding box was empty (e.g. invisible or
             non-default purpose geometry) -- if this is large, the map is missing obstacles.
    """
    # Caches bounds while traversing; only 'default'-purpose geometry is counted
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    obstacles, n_empty = [], 0

    # TraverseInstanceProxies: also walk inside instanced props (plain Traverse() skips them)
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        # Only prims PhysX treats as colliders
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue

        # World-space bound -> axis-aligned min/max box
        box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        if box.IsEmpty():
            n_empty += 1
            continue
        lo, hi = list(box.GetMin()), list(box.GetMax())

        # Boxes overlap only if their intervals overlap on every axis
        if all(lo[i] < region["max"][i] and hi[i] > region["min"][i] for i in range(3)):
            obstacles.append((str(prim.GetPath()), lo, hi))

    return obstacles, n_empty
