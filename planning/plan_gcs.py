"""Plan a smooth path through the IRIS sets with GCS (graph of convex sets, Drake).

results/iris_<world>.npz (mapping/iris_sets.py, grown if missing)
  1. GCS: sets = graph vertices, overlapping sets = edges -> shortest path from start to goal -> which sets, in what order
  2. smooth: one Bezier piece per set, all its control points inside the set (so the whole curve is), continuous up to
     jerk, hover to hover, total time T, minimum alpha-weighted |v|^2, |a|^2, |j|^2; the time per piece is optimised too
Saves results/path_<world>.npz in the same layout as plan_path.py; box_ids = the IRIS sets used, in path order.
No Isaac stage needed. Run in the container: /isaac-sim/python.sh -B /isaac-sim/drone_ws/sim/planning/plan_gcs.py
"""
import os
import sys
import time
from math import comb

import numpy as np

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(SIM_ROOT, "mapping"), os.path.join(SIM_ROOT, "planning"), SIM_ROOT]
import iris_sets  # noqa: E402
from plan_path import plot_path  # noqa: E402
from sim_config import GCS, PLANNING, RUN, TRAJECTORY  # noqa: E402
from scipy.optimize import minimize  # noqa: E402
from pydrake.geometry.optimization import GraphOfConvexSetsOptions, HPolyhedron, Point  # noqa: E402
from pydrake.planning import GcsTrajectoryOptimization  # noqa: E402
from pydrake.solvers import ClarabelSolver, MathematicalProgram  # noqa: E402

DEG = 7          # Bezier degree of a piece
CONT = 3         # continuous derivatives where two pieces meet (3 = up to jerk)


def shortest_set_sequence(sets, start, goal):
    """GCS shortest path. Returns (set ids in path order, corner points of the path (n + 1, 3))."""
    gcs = GcsTrajectoryOptimization(3)
    free = gcs.AddRegions([HPolyhedron(A, b) for A, b in sets], order=1, h_min=0.01, h_max=20.0, name="free")
    source = gcs.AddRegions([Point(start)], order=0, h_max=0.0, h_min=0.0, name="start")
    target = gcs.AddRegions([Point(goal)], order=0, h_max=0.0, h_min=0.0, name="goal")
    gcs.AddEdges(source, free)
    gcs.AddEdges(free, target)
    free.AddPathLengthCost(1.0)
    free.AddTimeCost(1e-3)                                   # tie-break only: no detours through extra sets
    opt = GraphOfConvexSetsOptions()
    opt.convex_relaxation = True
    opt.max_rounded_paths = GCS["max_rounded_paths"]
    opt.max_rounding_trials = 10 * GCS["max_rounded_paths"]
    opt.solver = opt.restriction_solver = opt.preprocessing_solver = ClarabelSolver()
    traj, result = gcs.SolvePath(source, target, opt)
    if not result.is_success():
        raise RuntimeError("[PLAN] GCS found no path (start and goal not connected through the IRIS sets)")
    corners = [start]
    for i in range(traj.get_number_of_segments()):
        q = traj.segment(i)
        if q.end_time() - q.start_time() > 1e-6:             # skip the start / goal points
            corners.append(q.value(q.end_time())[:, 0])
    corners = np.array(corners)
    # A straight piece is in a set when both its ends are. Go as far as possible in one set (greedy = fewest pieces).
    ids, points, i = [], [corners[0]], 0
    while i < len(corners) - 1:
        reach = [next((j for j in range(len(corners) - 1, i, -1)
                       if all(iris_sets.contains(A, b, c, 1e-4) for c in corners[i:j + 1])), i) for A, b in sets]
        k = int(np.argmax(reach))
        if reach[k] == i:
            raise RuntimeError("[PLAN] a GCS path piece is in no set - should not happen")
        i = reach[k]
        ids.append(k); points.append(corners[i])
    length = np.linalg.norm(np.diff(points, axis=0), axis=1).sum()
    print(f"[PLAN] GCS: {len(sets)} sets, shortest path {length:.2f} m", flush=True)
    return ids, np.array(points)


def diff_matrix(k):
    """D: k-th derivative control points = D @ control points, for a piece of duration 1."""
    D = np.eye(DEG + 1)
    for n in range(DEG, DEG - k, -1):
        D = n * (np.eye(n, n + 1, 1) - np.eye(n, n + 1)) @ D
    return D


def gram(n):
    """G: integral over [0, 1] of |Bezier of degree n|^2 = P^T G P."""
    return np.array([[comb(n, i) * comb(n, j) / comb(2 * n, i + j) for j in range(n + 1)] for i in range(n + 1)]) / (2 * n + 1)


D = [diff_matrix(k) for k in range(CONT + 1)]
Q = [D[k].T @ gram(DEG - k) @ D[k] for k in range(CONT + 1)]


def smooth_pieces(sets, ids, start, goal, h, T, alpha):
    """Best control points (n, DEG + 1, 3) for piece durations h * T (sum(h) = 1). Returns (cost, points) or (inf, None)."""
    prog, n = MathematicalProgram(), len(ids)
    P = [prog.NewContinuousVariables(DEG + 1, 3, f"P{i}") for i in range(n)]
    w = np.array([a * T ** (1 - 2 * k) for k, a in enumerate(alpha, 1)])       # derivative k scales with 1 / T^k
    scale = w.max()
    for i, k in enumerate(ids):
        A, b = sets[k]
        H = sum(w[m - 1] / scale * h[i] ** (1 - 2 * m) * Q[m] for m in range(1, len(alpha) + 1))
        for x in range(3):
            prog.AddQuadraticCost(2 * H, np.zeros(DEG + 1), P[i][:, x], is_convex=True)
        for c in range(DEG + 1):
            prog.AddLinearConstraint(A, np.full(len(b), -np.inf), b, P[i][c])
    for x in range(3):
        for i, side, q in ((0, 0, start), (n - 1, -1, goal)):                  # hover to hover: v = a = 0
            for m in range(3):
                prog.AddLinearEqualityConstraint(D[m][[side]], [q[x] if m == 0 else 0.0], P[i][:, x])
        for i in range(n - 1):
            for m in range(CONT + 1):
                r = (h[i] / h[i + 1]) ** m
                prog.AddLinearEqualityConstraint(np.hstack([D[m][[-1]], -r * D[m][[0]]]), [0.0],
                                                 np.concatenate([P[i][:, x], P[i + 1][:, x]]))
    res = ClarabelSolver().Solve(prog)
    if not res.is_success():
        return np.inf, None
    return res.get_optimal_cost() * scale, np.array([res.GetSolution(p) for p in P])


def smooth(sets, ids, points, T, alpha):
    """Smoothest curve through the sets ids, over the control points and the piece durations. Returns (cost, points, durations)."""
    start, goal = points[0], points[-1]
    seg = np.maximum(np.linalg.norm(np.diff(points, axis=0), axis=1), 0.5)
    z0 = np.log(seg / seg.sum())
    durations = lambda z: np.exp(z - z.max()) / np.exp(z - z.max()).sum()       # noqa: E731  positive, sum 1
    solve = lambda z: smooth_pieces(sets, ids, start, goal, durations(z), T, alpha)  # noqa: E731
    c0 = solve(z0)[0]
    if not np.isfinite(c0):
        raise RuntimeError("[PLAN] no smooth path through the GCS sets")
    z = z0
    if len(ids) > 1:
        f = lambda z: min(np.log(solve(z)[0] / c0), 50.0)                       # noqa: E731
        z = minimize(f, z0, method="L-BFGS-B", bounds=[(v - 3, v + 3) for v in z0],
                     options={"eps": 1e-3, "maxiter": GCS["time_iterations"]}).x
    cost, P = solve(z)
    if cost > c0:
        z, (cost, P) = z0, solve(z0)
    print(f"[PLAN] smoothing cost {c0:.4g} -> {cost:.4g} by re-timing the pieces", flush=True)
    return cost, P, durations(z) * T


def evaluate(P, h, t, k):
    """k-th derivative of the piecewise Bezier at times t -> (len(t), 3)."""
    ends = np.cumsum(h)
    i = np.minimum(np.searchsorted(ends, t, side="right"), len(h) - 1)
    s = np.clip((t - (ends[i] - h[i])) / h[i], 0.0, 1.0)
    n = DEG - k
    B = np.stack([comb(n, c) * s ** c * (1 - s) ** (n - c) for c in range(n + 1)], axis=1)
    return np.einsum("tc,tcx->tx", B, (D[k] @ P)[i]) / h[i][:, None] ** k


def plan(world, start, goal, T, alpha, dt, name=None):
    """Path through the IRIS sets of <world> from start to goal (hover to hover), duration T. Saves
    results/path_<world>.npz + .png, returns the npz path. RuntimeError if start / goal are not free or not connected.
    name = other file name than path_<world> (RUN["show_both_paths"])."""
    T, start, goal = float(T), np.array(start, float), np.array(goal, float)
    out = os.path.join(SIM_ROOT, "results", name or f"path_{world}")
    sets, seeds = iris_sets.add_points(world, *iris_sets.load_or_build(world), {"START": start, "GOAL": goal})

    t0 = time.time()
    ids, points = shortest_set_sequence(sets, start, goal)
    t1 = time.time()
    cost, P, h = smooth(sets, ids, points, T, alpha)
    print(f"[PLAN] GCS {t1 - t0:.2f} s, smoothing {time.time() - t1:.2f} s, sets {ids}, "
          f"piece times {np.round(h, 2)} s", flush=True)

    t = np.linspace(0.0, T, int(round(T / dt)) + 1)
    p, v, a, j = (evaluate(P, h, t, k) for k in range(4))
    outside = max(float((sets[k][0] @ P[i].T - sets[k][1][:, None]).max()) for i, k in enumerate(ids))
    if outside > 1e-3:
        raise RuntimeError(f"[PLAN] a control point is {outside:.4f} m outside its set")
    length = np.linalg.norm(np.diff(p, axis=0), axis=1).sum()
    peak = [np.linalg.norm(q, axis=1).max() for q in (v, a, j)]
    print(f"[PLAN] start {p[0].round(3)}, end {p[-1].round(3)}, length {length:.2f} m "
          f"(straight line {np.linalg.norm(goal - start):.2f} m), duration {T} s", flush=True)
    print(f"[PLAN] max |v| {peak[0]:.2f} m/s, max |a| {peak[1]:.2f} m/s^2, max |j| {peak[2]:.2f} m/s^3, "
          f"z range {p[:, 2].min():.2f}-{p[:, 2].max():.2f} m, control points inside their sets: True", flush=True)

    np.savez(out + ".npz", t=t, p=p, v=v, a=a, j=j, world=world, start=start, goal=goal, T=T, alpha=alpha, dt=dt,
             box_ids=np.array(ids, int), junctions=P[1:, 0])
    z = float(p[:, 2].mean())
    outlines = [q for q in (iris_sets.slice_outline(*sets[k], z) for k in ids) if q is not None]
    plot_path(out + ".png", np.load(os.path.join(SIM_ROOT, "results", f"map_{world}.npz")), t, p, v, a,
              f"{world} (GCS): {start} -> {goal}, T = {T} s, length {length:.1f} m", outlines)
    print(f"[PLAN] saved {out}.npz + .png", flush=True)
    return out + ".npz"


if __name__ == "__main__":
    plan(RUN["world"], TRAJECTORY["start_point"], TRAJECTORY["end_point"], PLANNING["T"], PLANNING["alpha"], PLANNING["dt"])
