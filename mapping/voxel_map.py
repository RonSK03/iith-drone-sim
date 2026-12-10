"""Voxel map of the stage's colliders + free-space boxes for the FPP/GCS planner.

Import only after SimulationApp has started (needs pxr).

Pipeline:  collider meshes -> occupied voxels (surface) -> fill enclosed cavities -> free voxels -> merged free boxes

Why voxels instead of one AABB per collider: a single collider can be two pillars joined by a roof
beam (SM_PillarPartA_9M); its AABB is a 9 m solid wall. Voxelizing the real triangles keeps the gap.
"""
import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # sim/, for sim_config
from sim_config import MAPPING

# ---------------- settings: edit these ----------------
# Box to scan, world metres. Only colliders overlapping it are mapped; its border counts as a wall.
# Default = single_drone_test_world, scaled x2 (28x28 m arena centred on the origin, 6 m walls, floor top z = 0).
REGION = {"min": [-14.0, -14.0, 0.0], "max": [14.0, 14.0, 6.0]}
RES = 0.1            # voxel edge [m]
PADDING = MAPPING["padding"]  # [x, y, z] m, set in sim_config.py: obstacles + region border grown by this per axis
MIN_BOX = 0.3        # free boxes thinner than this on any axis are dropped [m]
SKIP_RIGID_BODIES = True  # colliders under a RigidBodyAPI prim move (drones, dynamic objects) -> not part of the static map
# -------------------------------------------------------

# PhysX collision approximations that collide with the actual triangles -> voxelize the surface.
# Anything else (convexHull, boundingCube, boundingSphere, ...) collides with a solid hull -> fill the mesh AABB.
SURFACE_APPROX = {"none", "meshSimplification", "sdf", "convexDecomposition"}


class VoxelGrid:
    """Boolean occupancy grid over an axis-aligned region. Voxel (i, j, k) covers
    [origin + (i, j, k) * res, origin + (i+1, j+1, k+1) * res)."""

    def __init__(self, region, res):
        self.res = res
        self.origin = np.array(region["min"], float)
        self.region_max = np.array(region["max"], float)  # grid rounds up to whole voxels; boxes get clipped to this
        self.shape = tuple(np.ceil((np.array(region["max"]) - self.origin) / res).astype(int))
        self.occ = np.zeros(self.shape, bool)

    def mark_points(self, pts):
        idx = np.floor((pts - self.origin) / self.res).astype(int)
        ok = np.all((idx >= 0) & (idx < self.shape), axis=1)
        idx = idx[ok]
        self.occ[idx[:, 0], idx[:, 1], idx[:, 2]] = True

    def mark_box(self, lo, hi):
        i = np.clip(np.floor((np.array(lo) - self.origin) / self.res).astype(int), 0, self.shape)
        j = np.clip(np.ceil((np.array(hi) - self.origin) / self.res).astype(int), 0, self.shape)
        self.occ[i[0]:j[0], i[1]:j[1], i[2]:j[2]] = True


def _world_triangles(mesh, xf_cache):
    """World-space triangles (N, 3, 3) of a UsdGeom.Mesh (polygons fan-triangulated)."""
    pts = mesh.GetPointsAttr().Get()
    counts = mesh.GetFaceVertexCountsAttr().Get()
    indices = mesh.GetFaceVertexIndicesAttr().Get()
    if not pts or not counts or not indices:
        return np.zeros((0, 3, 3))
    pts = np.asarray(pts, float)
    m = np.asarray(xf_cache.GetLocalToWorldTransform(mesh.GetPrim()))  # row-vector convention
    pts = pts @ m[:3, :3] + m[3, :3]
    indices = np.asarray(indices)
    tris, start = [], 0
    for c in counts:
        f = indices[start:start + c]
        for t in range(1, c - 1):
            tris.append((f[0], f[t], f[t + 1]))
        start += c
    return pts[np.asarray(tris)] if tris else np.zeros((0, 3, 3))


def _sample_triangles(tris, step):
    """Points on every triangle, spaced <= step, so each voxel the surface crosses gets a sample."""
    out = []
    for a, b, c in tris:
        n = int(np.ceil(max(np.linalg.norm(b - a), np.linalg.norm(c - a), np.linalg.norm(c - b)) / step))
        n = max(n, 1)
        u, v = np.meshgrid(np.arange(n + 1), np.arange(n + 1), indexing="ij")
        keep = (u + v) <= n
        u, v = u[keep] / n, v[keep] / n
        out.append(a + np.outer(u, b - a) + np.outer(v, c - a))
    return np.concatenate(out) if out else np.zeros((0, 3))


def _mark_filled(grid, pts):
    """Mark one object's surface samples, then fill its inside slice by slice (z = const).
    Per object and in 2D, so a shape that is open somewhere (open-top bucket, carton without a bottom,
    a mesh seam) still gets a solid inside wherever its horizontal cross-section is a closed ring.
    Done per object so the gap between two different objects is never filled."""
    idx = np.floor((pts - grid.origin) / grid.res).astype(int)
    idx = idx[np.all((idx >= 0) & (idx < grid.shape), axis=1)]
    if not len(idx):
        return
    lo, hi = idx.min(axis=0), idx.max(axis=0) + 1
    local = np.zeros(hi - lo, bool)
    local[tuple((idx - lo).T)] = True
    # 2-voxel margin so closing near the local box edge is not clipped
    local = np.pad(local, ((2, 2), (2, 2), (0, 0)))
    ring = np.ones((3, 3), bool)
    for k in range(local.shape[2]):
        s = local[:, :, k]
        # closing bridges gaps up to 2 voxels in the outline (open carton, seam) before filling the inside
        local[:, :, k] = s | ndimage.binary_fill_holes(ndimage.binary_closing(s, structure=ring))
    local = local[2:-2, 2:-2]
    grid.occ[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]] |= local


def pad(grid, padding):
    """Occupancy grown by padding = [px, py, pz] metres (one number = same on all axes): every occupied voxel
    becomes a box of half-size padding (Minkowski sum with that box), e.g. the box around the KF uncertainty
    ellipsoid. Rounded UP to whole voxels. The region border counts as a wall too, so free space keeps the
    padding from it. Returns a new VoxelGrid; free voxels are where the drone CENTRE may be."""
    r = np.ceil(np.broadcast_to(np.asarray(padding, float), (3,)) / grid.res - 1e-9).astype(int)
    out = VoxelGrid({"min": grid.origin, "max": grid.region_max}, grid.res)
    big = np.pad(grid.occ, [(r[0], r[0]), (r[1], r[1]), (r[2], r[2])], constant_values=True)
    big = ndimage.maximum_filter(big, size=tuple(2 * r + 1))
    out.occ = big[r[0]:big.shape[0] - r[0], r[1]:big.shape[1] - r[1], r[2]:big.shape[2] - r[2]]
    return out


def _world_box(prim, bbox_cache, xf_cache):
    """World AABB (min, max) of a collider. For shape prims (Cube, Cylinder, Sphere, ...) the extent is
    recomputed from size/radius/height: the authored `extent` can be stale (isaacsim FixedCuboid stores it
    already scaled, then the xform scales it again -> a 0.6x0.6x2.5 pillar reads 0.36x0.36x6.25)."""
    if prim.IsA(UsdGeom.Gprim) and not prim.IsA(UsdGeom.Mesh):
        ext = UsdGeom.Boundable.ComputeExtentFromPlugins(UsdGeom.Boundable(prim), Usd.TimeCode.Default())
        if ext:
            r = Gf.BBox3d(Gf.Range3d(Gf.Vec3d(*ext[0]), Gf.Vec3d(*ext[1])),
                          xf_cache.GetLocalToWorldTransform(prim)).ComputeAlignedRange()
            return r.GetMin(), r.GetMax()
    r = bbox_cache.ComputeWorldBound(prim).ComputeAlignedRange()
    return (None, None) if r.IsEmpty() else (r.GetMin(), r.GetMax())


def _in_rigid_body(prim):
    while prim and prim.IsValid():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return True
        prim = prim.GetParent()
    return False


def _overlaps(lo, hi, region):
    return all(lo[i] < region["max"][i] and hi[i] > region["min"][i] for i in range(3))


def build_occupancy(stage, region, res=0.1):
    """Voxelize every collider overlapping region. Returns (VoxelGrid, stats dict)."""
    grid = VoxelGrid(region, res)
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    xf = UsdGeom.XformCache()
    stats = {"colliders": 0, "surface": 0, "solid_box": 0, "skipped_rigid": [], "approx": {}, "objects": []}

    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        lo, hi = _world_box(prim, bbox, xf)
        if lo is None or not _overlaps(lo, hi, region):
            continue
        if SKIP_RIGID_BODIES and _in_rigid_body(prim):
            stats["skipped_rigid"].append(str(prim.GetPath()))
            continue
        stats["colliders"] += 1
        stats["objects"].append((str(prim.GetPath()), tuple(lo), tuple(hi)))
        attr = prim.GetAttribute("physics:approximation")
        approx = str(attr.Get()) if attr and attr.HasAuthoredValue() else "none"
        stats["approx"][approx] = stats["approx"].get(approx, 0) + 1

        # Meshes making up this collider: the prim itself, or Mesh descendants (collider on an Xform)
        meshes = [UsdGeom.Mesh(p) for p in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()) if p.IsA(UsdGeom.Mesh)]
        if approx in SURFACE_APPROX and meshes:
            pts = [_sample_triangles(t, res * 0.5) for t in (_world_triangles(m, xf) for m in meshes) if len(t)]
            if pts:
                _mark_filled(grid, np.concatenate(pts))
            stats["surface"] += 1
        else:  # solid hull / primitive shape / no mesh -> conservative: fill its AABB
            grid.mark_box(lo, hi)
            stats["solid_box"] += 1

    # Surface voxelization leaves closed objects hollow. Free space the drone can reach is the
    # largest connected free region; every other free pocket (inside pillars, boxes, ...) -> occupied.
    labels, n = ndimage.label(~grid.occ)
    if n > 1:
        sizes = np.bincount(labels.ravel())
        sizes[0] = 0
        main = sizes.argmax()
        enclosed = (labels != main) & (labels != 0)
        stats["enclosed_pockets"] = n - 1
        stats["enclosed_voxels"] = int(enclosed.sum())
        grid.occ |= enclosed
    stats["free_fraction"] = float(1 - grid.occ.mean())
    return grid, stats


def free_boxes(grid, min_size=0.0):
    """Free-space boxes for the planner, in world metres: list of (min_xyz, max_xyz).
    1. greedy cover of the free voxels (disjoint boxes, touching faces only)
    2. grow every box face-by-face as far as free space allows -> boxes overlap their neighbours
       (the planner moves between boxes through their intersections)
    3. drop boxes contained in another one, then boxes thinner than min_size on any axis
    Returns (L, U, stats): L, U are (N, 3) arrays, box n = [L[n], U[n]] (lower / upper corner, metres),
    i.e. the format fastpathplanning's SafeSet(L, U) takes."""
    cells = _greedy_cover(grid)
    cells = [_grow(grid.occ, c) for c in cells]
    n_cover = len(cells)
    cells = _drop_contained(cells)
    n_unique = len(cells)
    m = int(round(min_size / grid.res))
    kept = [c for c in cells if min(c[1][a] - c[0][a] for a in range(3)) >= m]
    stats = {"cover": n_cover, "after_dedupe": n_unique, "after_min_size": len(kept),
             "free_covered": _covered_fraction(grid, kept), "components": _components(kept),
             # sanity check: no box contains a single occupied voxel of the grid it was built from
             "collision_free": not any(grid.occ[a[0]:b[0], a[1]:b[1], a[2]:b[2]].any() for a, b in kept)}
    lo = np.array([c[0] for c in kept], float).reshape(-1, 3)
    hi = np.array([c[1] for c in kept], float).reshape(-1, 3)
    L = grid.origin + lo * grid.res
    U = np.minimum(grid.origin + hi * grid.res, grid.region_max)
    return L, U, stats


def scan_free_boxes(stage, region=REGION, res=RES, padding=PADDING, min_size=MIN_BOX):
    """Whole pipeline with the settings above: colliders -> voxels -> pad for drone size -> free boxes.
    Returns (L, U, info); L, U are where the drone CENTRE may be. info: 'occupancy' and 'boxes' stats dicts,
    'grid' (obstacles) and 'padded' (obstacles grown by padding) VoxelGrids, 'settings'."""
    grid, occ_stats = build_occupancy(stage, region, res)
    padded = pad(grid, padding)
    L, U, box_stats = free_boxes(padded, min_size)
    settings = {"region_min": region["min"], "region_max": region["max"], "res": res,
                "padding": padding, "min_box": min_size}
    return L, U, {"occupancy": occ_stats, "boxes": box_stats, "grid": grid, "padded": padded, "settings": settings}


def save_map(path, L, U, info, world=""):
    """One .npz per map: L, U (what the planner needs) + world name + settings + both voxel grids (for plots)."""
    s = info["settings"]
    np.savez_compressed(path, L=L, U=U, world=world, region_min=s["region_min"], region_max=s["region_max"],
                        res=s["res"], padding=s["padding"], min_box=s["min_box"],
                        occ=info["grid"].occ, occ_padded=info["padded"].occ)


def load_map(path):
    """Returns (L, U, meta): meta has world, region_min/max, res, padding, min_box, occ, occ_padded."""
    d = np.load(path)
    meta = {k: (d[k].item() if d[k].ndim == 0 else d[k]) for k in d.files if k not in ("L", "U")}
    return d["L"], d["U"], meta


def _grow(occ, cell):
    """Expand box [lo, hi) (voxel indices) one layer at a time on each of the 6 faces while the new layer is free."""
    lo, hi = list(cell[0]), list(cell[1])
    grew = True
    while grew:
        grew = False
        for a in range(3):
            sl = [slice(lo[0], hi[0]), slice(lo[1], hi[1]), slice(lo[2], hi[2])]
            if lo[a] > 0:
                sl[a] = slice(lo[a] - 1, lo[a])
                if not occ[tuple(sl)].any():
                    lo[a] -= 1; grew = True
            if hi[a] < occ.shape[a]:
                sl[a] = slice(hi[a], hi[a] + 1)
                if not occ[tuple(sl)].any():
                    hi[a] += 1; grew = True
    return tuple(lo), tuple(hi)


def _drop_contained(cells):
    cells = sorted(set(cells), key=lambda c: -np.prod(np.subtract(c[1], c[0])))  # biggest first
    lo = np.array([c[0] for c in cells]); hi = np.array([c[1] for c in cells])
    keep = np.ones(len(cells), bool)
    for i in range(len(cells)):
        inside = np.all(lo[:i][keep[:i]] <= lo[i], axis=1) & np.all(hi[:i][keep[:i]] >= hi[i], axis=1)
        if inside.any():
            keep[i] = False
    return [c for c, k in zip(cells, keep) if k]


def _covered_fraction(grid, cells):
    cov = np.zeros(grid.shape, bool)
    for lo, hi in cells:
        cov[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]] = True
    free = ~grid.occ
    return float((cov & free).sum() / max(free.sum(), 1))


def _components(cells):
    """Number of connected groups of boxes (two boxes connect if they overlap with positive volume)."""
    if not cells:
        return 0
    lo = np.array([c[0] for c in cells]); hi = np.array([c[1] for c in cells])
    ov = np.all(np.minimum(hi[:, None], hi[None]) - np.maximum(lo[:, None], lo[None]) > 0, axis=2)
    n, _ = connected_components(csr_matrix(ov), directed=False)
    return int(n)


def _greedy_cover(grid):
    """Disjoint boxes (voxel index [lo, hi)) covering every free voxel: grow z, then y, then x."""
    todo = ~grid.occ
    nx, ny, nz = grid.shape
    boxes = []
    for i, j, k in zip(*np.nonzero(todo)):  # C order: x-major
        if not todo[i, j, k]:
            continue
        # grow along z first (contiguous in memory), then y, then x
        k2 = k
        while k2 + 1 < nz and todo[i, j, k2 + 1]:
            k2 += 1
        j2 = j
        while j2 + 1 < ny and todo[i, j2 + 1, k:k2 + 1].all():
            j2 += 1
        i2 = i
        while i2 + 1 < nx and todo[i2 + 1, j:j2 + 1, k:k2 + 1].all():
            i2 += 1
        todo[i:i2 + 1, j:j2 + 1, k:k2 + 1] = False
        boxes.append(((int(i), int(j), int(k)), (int(i2) + 1, int(j2) + 1, int(k2) + 1)))
    return boxes
