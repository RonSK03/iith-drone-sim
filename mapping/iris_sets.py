"""Free space as overlapping convex sets, grown with IRIS (Drake), for the GCS planner.

results/map_<world>.npz (padded voxel grid from build_map.py) -> results/iris_<world>.npz + .png
Loop: pick a seed in free space that is in no obstacle and in no set yet -> IRIS grows a convex set around it ->
mark what it covers -> repeat until IRIS["coverage"] of the free space is covered and all sets are connected.
Seed = the point deepest inside the uncovered free space (farthest from obstacles, border and existing sets).
The obstacles are already padded, so the sets are where the drone CENTRE may be. Set n = {x : A[n] x <= b[n]}.

No Isaac stage needed. Run in the container: /isaac-sim/python.sh -B /isaac-sim/drone_ws/sim/mapping/iris_sets.py [world]
"""
import hashlib
import json
import os
import sys
import time

import numpy as np

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(os.path.dirname(SIM_ROOT), "pylibs"), SIM_ROOT]
from scipy import ndimage  # noqa: E402
from scipy.sparse.csgraph import connected_components  # noqa: E402
from scipy.spatial import HalfspaceIntersection  # noqa: E402
from pydrake.geometry.optimization import HPolyhedron, Iris, IrisOptions  # noqa: E402
from sim_config import IRIS, RUN  # noqa: E402

TOL = 1e-6


def obstacle_boxes(occ):
    """Boxes (voxel index [lo, hi)) that together cover exactly the occupied voxels. Each is grown as far as the
    obstacle goes, so they overlap; IRIS needs convex obstacles and is faster with few of them."""
    todo, boxes = occ.copy(), []
    while todo.any():
        lo = np.array(np.unravel_index(todo.argmax(), occ.shape))
        hi = lo + 1
        grew = True
        while grew:
            grew = False
            for a in range(3):
                for side in (0, 1):
                    layer = [slice(l, h) for l, h in zip(lo, hi)]
                    k = hi[a] if side else lo[a] - 1
                    if not 0 <= k < occ.shape[a]:
                        continue
                    layer[a] = slice(k, k + 1)
                    if occ[tuple(layer)].all():
                        if side:
                            hi[a] += 1
                        else:
                            lo[a] -= 1
                        grew = True
        todo[tuple(slice(l, h) for l, h in zip(lo, hi))] = False
        boxes.append((lo, hi))
    return boxes


class FreeSpace:
    """Padded voxel map cut to the bounding box of its free voxels (= the IRIS domain) + the obstacles as convex boxes."""

    def __init__(self, map_npz):
        d = np.load(map_npz)
        occ, res, origin = d["occ_padded"], float(d["res"]), np.array(d["region_min"], float)
        free = np.argwhere(~occ)
        if not len(free):
            raise RuntimeError(f"[IRIS] {map_npz} has no free space (padding too big?)")
        i, j = free.min(axis=0), free.max(axis=0) + 1
        self.res = res
        self.lo = origin + i * res
        self.hi = np.minimum(origin + j * res, d["region_max"])
        self.occ = occ[i[0]:j[0], i[1]:j[1], i[2]:j[2]]
        self.domain = HPolyhedron.MakeBox(self.lo, self.hi)
        self.obstacles = [HPolyhedron.MakeBox(self.lo + a * res, self.lo + b * res) for a, b in obstacle_boxes(self.occ)]
        axes = [self.lo[a] + (np.arange(self.occ.shape[a]) + 0.5) * res for a in range(3)]
        self.centres = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1)

    def is_free(self, q):
        if np.any(q < self.lo) or np.any(q > self.hi):
            return False
        k = np.minimum(((q - self.lo) / self.res).astype(int), np.array(self.occ.shape) - 1)
        return not self.occ[tuple(k)]

    def inside(self, A, b, tol=TOL):
        """Voxel centres inside {A x <= b}, as a grid."""
        out = np.ones(self.occ.shape, bool)
        for a, c in zip(A, b):
            out &= self.centres @ a <= c + tol
        return out

    def grow(self, seed):
        """IRIS set around seed -> (A, b), rows normalised, redundant faces removed."""
        opt = IrisOptions()
        opt.require_sample_point_is_contained = True
        P = Iris(self.obstacles, np.asarray(seed, float), self.domain, opt).ReduceInequalities()
        A, b = P.A(), P.b()
        n = np.linalg.norm(A, axis=1)
        A, b = A / n[:, None], b / n
        if (self.inside(A, b, -1e-4) & self.occ).any():
            raise RuntimeError(f"[IRIS] set grown from {np.round(seed, 2)} touches an obstacle")
        return A, b


def contains(A, b, q, tol=TOL):
    return bool(np.all(A @ q <= b + tol))


def overlaps(sets):
    """(n, n) bool: the two sets share at least a point."""
    P = [HPolyhedron(A, b) for A, b in sets]
    M = np.eye(len(P), dtype=bool)
    for i in range(len(P)):
        for j in range(i):
            M[i, j] = M[j, i] = P[i].IntersectsWith(P[j])
    return M


def n_groups(sets):
    return int(connected_components(overlaps(sets), directed=False)[0]) if sets else 0


def grow_sets(space, coverage, max_sets):
    """The seed loop. Returns (sets [(A, b)], seeds, covered fraction, number of connected groups)."""
    free = ~space.occ
    todo, total = free.copy(), int(free.sum())
    sets, seeds, groups = [], [], 0
    while todo.any() and len(sets) < max_sets:
        if 1 - todo.sum() / total >= coverage:
            groups = n_groups(sets)
            if groups == 1:
                break
        depth = ndimage.distance_transform_edt(np.pad(todo, 1))[1:-1, 1:-1, 1:-1]
        k = np.unravel_index(depth.argmax(), depth.shape)          # in no obstacle and in no set
        A, b = space.grow(space.centres[k])
        sets.append((A, b))
        seeds.append(space.centres[k])
        todo &= ~space.inside(A, b)
        todo[k] = False                                            # always progress, also with numerical trouble
        print(f"[IRIS] set {len(sets) - 1}: seed {np.round(seeds[-1], 2)}, {len(b)} faces, "
              f"covered {100 * (1 - todo.sum() / total):.1f} %", flush=True)
    return sets, seeds, 1 - todo.sum() / total, n_groups(sets)


def edges(A, b):
    """Edges of the polytope {A x <= b} as (starts, ends), each (n, 3): vertex pairs that share two faces."""
    c = HPolyhedron(A, b).ChebyshevCenter()
    V = HalfspaceIntersection(np.column_stack([A, -b]), c).intersections
    V = V[np.unique(np.round(V, 5), axis=0, return_index=True)[1]]
    on = np.abs(V @ A.T - b) < 1e-4
    pairs = [(i, j) for i in range(len(V)) for j in range(i) if np.sum(on[i] & on[j]) >= 2]
    return V[[i for i, _ in pairs]], V[[j for _, j in pairs]]


def slice_outline(A, b, z):
    """Cross-section of the set at height z: (n, 2) corners in order, or None if the set is not there."""
    s, e = edges(A, b)
    cross = (s[:, 2] - z) * (e[:, 2] - z) < 0
    if cross.sum() < 3:
        return None
    s, e = s[cross], e[cross]
    q = (s + ((z - s[:, 2]) / (e[:, 2] - s[:, 2]))[:, None] * (e - s))[:, :2]
    c = q - q.mean(axis=0)
    return q[np.argsort(np.arctan2(c[:, 1], c[:, 0]))]


def _fingerprint(map_npz):
    """Changes when the padded map or the IRIS settings change -> the saved sets are out of date."""
    d = np.load(map_npz)
    h = hashlib.sha1(np.packbits(d["occ_padded"]).tobytes())
    h.update(json.dumps([d["occ_padded"].shape, d["region_min"].tolist(), d["region_max"].tolist(), float(d["res"]),
                         IRIS], sort_keys=True).encode())
    return h.hexdigest()


def _files(world):
    return [os.path.join(SIM_ROOT, "results", f) for f in (f"map_{world}.npz", f"iris_{world}.npz", f"iris_{world}.png")]


def save(world, sets, seeds):
    map_npz, out_npz, _ = _files(world)
    np.savez_compressed(out_npz, A=np.concatenate([A for A, _ in sets]), b=np.concatenate([b for _, b in sets]),
                        faces=[len(b) for _, b in sets], seeds=np.array(seeds), fingerprint=_fingerprint(map_npz))


def load(world):
    """Saved sets -> (sets [(A, b)], seeds), or None if missing or out of date."""
    map_npz, out_npz, _ = _files(world)
    if not os.path.exists(out_npz):
        return None
    d = np.load(out_npz)
    if str(d["fingerprint"]) != _fingerprint(map_npz):
        print("[IRIS] map or IRIS settings changed -> growing the sets again", flush=True)
        return None
    cut = np.cumsum(d["faces"])[:-1]
    return list(zip(np.split(d["A"], cut), np.split(d["b"], cut))), list(d["seeds"])


def plot(world, space, sets, seeds):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    z = 0.5 * (space.lo[2] + space.hi[2])
    k = space.occ.shape[2] // 2
    fig, ax = plt.subplots(figsize=(11, 11))
    ax.imshow(space.occ[:, :, k].T, origin="lower", cmap="Greys", vmin=0, vmax=2, interpolation="nearest",
              extent=[space.lo[0], space.hi[0], space.lo[1], space.hi[1]])
    for n, ((A, b), s) in enumerate(zip(sets, seeds)):
        q, c = slice_outline(A, b, z), plt.cm.tab20(n % 20)
        if q is not None:
            ax.fill(*q.T, fc=(*c[:3], 0.12), ec=c, lw=1.2)
            ax.plot(*s[:2], ".", color=c); ax.annotate(str(n), s[:2], fontsize=8)
    ax.set_title(f"{world}: {len(sets)} IRIS sets, slice z = {z:.2f} m (grey = padded obstacle, dots = seeds)")
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_aspect("equal")
    fig.savefig(_files(world)[2], dpi=100, bbox_inches="tight")
    plt.close(fig)


def build(world):
    """Grow the sets for results/map_<world>.npz and save them. Returns (sets, seeds)."""
    t0 = time.time()
    space = FreeSpace(_files(world)[0])
    print(f"[IRIS] {len(space.obstacles)} obstacle boxes, drone centre region {space.lo.round(2)} .. {space.hi.round(2)}", flush=True)
    sets, seeds, covered, groups = grow_sets(space, IRIS["coverage"], IRIS["max_sets"])
    print(f"[IRIS] {len(sets)} sets, {100 * covered:.1f} % of the free space covered, connected groups: {groups}, "
          f"{time.time() - t0:.1f} s", flush=True)
    if covered < IRIS["coverage"] or groups > 1:
        print(f"[IRIS] WARNING: wanted {100 * IRIS['coverage']:.1f} % in one connected group "
              f"(max_sets = {IRIS['max_sets']})", flush=True)
    save(world, sets, seeds)
    plot(world, space, sets, seeds)
    return sets, seeds


def load_or_build(world):
    return load(world) or build(world)


def add_points(world, sets, seeds, points):
    """Make sure every point is in a set: a free point in no set becomes one more seed. Points in an obstacle -> error."""
    space, n = None, len(sets)
    for name, q in points.items():
        if any(contains(A, b, q) for A, b in sets):
            continue
        space = space or FreeSpace(_files(world)[0])
        if not space.is_free(q):
            raise RuntimeError(f"[IRIS] {name} {q} is in an obstacle, in the padding or outside the region - move it")
        sets.append(space.grow(q))
        seeds.append(q)
        print(f"[IRIS] {name} {q} was in no set -> set {len(sets) - 1} grown from it", flush=True)
    if len(sets) > n:
        save(world, sets, seeds)
    return sets, seeds


if __name__ == "__main__":
    build(sys.argv[1] if len(sys.argv) > 1 else RUN["world"])
