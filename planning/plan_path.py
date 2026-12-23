"""Plan a smooth path through the saved free boxes with fastpathplanning (fpp).

results/map_<WORLD>.npz (L, U from mapping/build_map.py) -> fpp.SafeSet(L, U) -> fpp.plan(...) -> p(t)
Saves results/path_<WORLD>.npz (t, p, v, a, j sampled every DT) and results/path_<WORLD>.png.
No Isaac stage needed. Run in the container:
    cd /tmp && /isaac-sim/python.sh -B /isaac-sim/drone_ws/sim/planning/plan_path.py
"""
import os
import sys
import time

import numpy as np

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WS_ROOT = os.path.dirname(SIM_ROOT)
sys.path[:0] = [os.path.join(WS_ROOT, "pylibs"), os.path.join(SIM_ROOT, "fastpathplanning"), SIM_ROOT]
import fastpathplanning as fpp  # noqa: E402
from sim_config import TRAJECTORY, PLANNING, RUN  # noqa: E402

# Settings are in sim_config.py: world = RUN["world"], start / goal = TRAJECTORY, T / alpha / dt = PLANNING.


def inside_any(q, L, U, tol=1e-6):
    return bool(np.any(np.all((q >= L - tol) & (q <= U + tol), axis=1)))


def sample(curve, ts):
    return np.array([curve(t) for t in ts])


def plot_path(path_png, d, t, p, v, a, title, outlines=None):
    """outlines = (n, 2) polygons to draw (IRIS sets of the GCS path); None = the free boxes."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    L, U, res = d["L"], d["U"], float(d["res"])
    o = np.array(d["region_min"], float)
    occ, pad = d["occ"], d["occ_padded"]
    k = min(int((np.mean(p[:, 2]) - o[2]) / res), occ.shape[2] - 1)  # slice at the path's mean height
    img = pad[:, :, k].astype(int) + occ[:, :, k].astype(int)
    ext = [o[0], o[0] + occ.shape[0] * res, o[1], o[1] + occ.shape[1] * res]

    fig = plt.figure(figsize=(16, 9))
    ax = fig.add_axes([0.04, 0.07, 0.52, 0.85])
    ax.imshow(img.T, origin="lower", extent=ext, interpolation="nearest", vmin=0, vmax=2,
              cmap=matplotlib.colors.ListedColormap(["white", "#c8c8c8", "#202020"]))
    if outlines is None:
        for l, u in zip(L, U):
            ax.add_patch(Rectangle(l[:2], *(u[:2] - l[:2]), fill=False, lw=0.5, ec="#7aa6d6"))
    for q in outlines or []:
        ax.fill(*q.T, fc=(0.48, 0.65, 0.84, 0.15), ec="#7aa6d6", lw=1.0)
    sc = ax.scatter(p[:, 0], p[:, 1], c=t, s=4, cmap="viridis", zorder=3)
    ax.plot(*p[0, :2], "go", ms=10, zorder=4, label="start")
    ax.plot(*p[-1, :2], "r*", ms=14, zorder=4, label="goal")
    fig.colorbar(sc, ax=ax, fraction=0.04, label="t [s]")
    ax.set_aspect("equal"); ax.legend(loc="upper left")
    ax.set_title(f"top view (slice z = {o[2] + (k + 0.5) * res:.2f} m): black obstacle, grey padding, blue = free sets")
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")

    rows = [("z [m]", p[:, 2]), ("|v| [m/s]", np.linalg.norm(v, axis=1)), ("|a| [m/s^2]", np.linalg.norm(a, axis=1))]
    for i, (lab, y) in enumerate(rows):
        axr = fig.add_axes([0.64, 0.70 - i * 0.30, 0.33, 0.22])
        axr.plot(t, y); axr.set_ylabel(lab); axr.grid(alpha=0.3)
        if i == 2:
            axr.set_xlabel("t [s]")
    fig.suptitle(title)
    fig.savefig(path_png, dpi=100)
    plt.close(fig)


def plan(world, start, goal, T, alpha, dt, name=None):
    """FPP path through the free boxes of results/map_<world>.npz from start to goal (hover to hover), duration T.
    Saves results/path_<world>.npz (t, p, v, a, j every dt, box_ids, junctions, ...) + .png. Returns the npz path.
    name = other file name than path_<world> (RUN["show_both_paths"]).
    Raises RuntimeError if start / goal are outside the free boxes or no path is found."""
    WORLD, T, ALPHA, DT = world, float(T), list(alpha), float(dt)
    map_npz = os.path.join(SIM_ROOT, "results", f"map_{WORLD}.npz")
    out_npz = os.path.join(SIM_ROOT, "results", f"{name or 'path_' + WORLD}.npz")
    out_png = os.path.join(SIM_ROOT, "results", f"{name or 'path_' + WORLD}.png")
    d = np.load(map_npz)
    L, U = d["L"], d["U"]
    start, goal = np.array(start, float), np.array(goal, float)
    print(f"[PLAN] map {map_npz}: {len(L)} boxes", flush=True)
    for name, q in (("START", start), ("GOAL", goal)):
        if not inside_any(q, L, U):
            raise RuntimeError(f"[PLAN] {name} {q} is not inside any free box (obstacle, padding or outside region) - move it")

    t0 = time.time()
    S = fpp.SafeSet(L, U, verbose=False)
    t_set = time.time() - t0
    t0 = time.time()
    hover = {1: np.zeros(3), 2: np.zeros(3)}  # velocity and acceleration = 0 at start and end (hover to hover)
    path = fpp.plan(S, start, goal, T, ALPHA, der_init=hover, der_term=hover, verbose=False)
    t_plan = time.time() - t0
    if path is None:
        raise RuntimeError("[PLAN] fpp found no path (start and goal not connected)")
    print(f"[PLAN] SafeSet {t_set:.2f} s, plan {t_plan:.2f} s, {len(path.beziers)} Bezier pieces", flush=True)

    vel = path.derivative(); acc = vel.derivative(); jerk = acc.derivative()
    t = np.linspace(0.0, T, int(round(T / DT)) + 1)
    p, v, a, j = sample(path, t), sample(vel, t), sample(acc, t), sample(jerk, t)

    inside = np.array([inside_any(q, L, U) for q in p])
    length = np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1))
    print(f"[PLAN] start {p[0].round(3)} (want {start}), end {p[-1].round(3)} (want {goal})", flush=True)
    print(f"[PLAN] v start {v[0].round(4)}, v end {v[-1].round(4)}, a start {a[0].round(4)}, a end {a[-1].round(4)}", flush=True)
    print(f"[PLAN] samples inside boxes: {inside.sum()}/{len(p)}", flush=True)
    print(f"[PLAN] length {length:.2f} m (straight line {np.linalg.norm(goal - start):.2f} m), duration {T} s", flush=True)
    print(f"[PLAN] max |v| {np.linalg.norm(v, axis=1).max():.2f} m/s, max |a| {np.linalg.norm(a, axis=1).max():.2f} m/s^2, "
          f"max |j| {np.linalg.norm(j, axis=1).max():.2f} m/s^3, z range {p[:, 2].min():.2f}-{p[:, 2].max():.2f} m", flush=True)

    # Boxes the path uses. fpp keeps every control point of Bezier piece i inside its box, but plan() does not
    # return which box, so recover it: every box that contains ALL control points of the piece (where boxes
    # overlap a piece can fit in several -> all of them are kept).
    piece_boxes = [[k for k in range(len(L)) if np.all(b.points >= L[k] - 1e-6) and np.all(b.points <= U[k] + 1e-6)]
                   for b in path.beziers]
    if any(not ids for ids in piece_boxes):
        raise RuntimeError("[PLAN] a path piece is inside no box - should not happen, check fpp output")
    box_ids = list(dict.fromkeys(k for ids in piece_boxes for k in ids))  # path order, no repeats
    # Transition points: piece i ends where piece i+1 starts; fpp puts that point in the overlap of their boxes.
    junctions = np.array([b.points[-1] for b in path.beziers[:-1]]).reshape(-1, 3)
    in_overlap = [any(inside_any(q, L[[k]], U[[k]]) for k in piece_boxes[i]) and
                  any(inside_any(q, L[[k]], U[[k]]) for k in piece_boxes[i + 1]) for i, q in enumerate(junctions)]
    for i, ids in enumerate(piece_boxes):
        b = path.beziers[i]
        print(f"[PLAN] piece {i}: t {b.a:.2f}-{b.b:.2f} s in box(es) {ids}", flush=True)
    print(f"[PLAN] path boxes {box_ids}; {len(junctions)} transition points, all in box overlaps: {all(in_overlap)}", flush=True)

    np.savez(out_npz, t=t, p=p, v=v, a=a, j=j, world=WORLD, start=start, goal=goal, T=T, alpha=ALPHA, dt=DT,
             box_ids=np.array(box_ids, int), junctions=junctions)
    print(f"[PLAN] saved {out_npz}  ({len(t)} samples)", flush=True)
    plot_path(out_png, d, t, p, v, a, f"{WORLD}: {start} -> {goal}, T = {T} s, length {length:.1f} m, "
                                      f"{inside.sum()}/{len(p)} samples inside boxes")
    print(f"[PLAN] saved {out_png}", flush=True)
    return out_npz


def main():
    plan(RUN["world"], TRAJECTORY["start_point"], TRAJECTORY["end_point"], PLANNING["T"], PLANNING["alpha"], PLANNING["dt"])


if __name__ == "__main__":
    main()
