"""Debug-draw overlays for sim/main.py (isaacsim.util.debug_draw). Import only after SimulationApp has started.

Overlay(L, U, path, show_path, show_path_boxes, show_all_boxes):
    draw_static()            clear everything, draw the switched-on static layers (all boxes / path boxes / path)
    draw_ellipsoid(mu, Sigma, k)   clear points, redraw the markers + the k-sigma ellipsoid
    update_trail(p)          add a trail segment once the drone moved TRAIL_MIN_STEP
Lines = boxes, path, trail; points = transition / start / end markers, ellipsoid. clear_points() also removes the markers,
so they are redrawn with every ellipsoid frame.
Look (colours, widths) = mapping/view_map.py (all boxes) and mapping/view_path_boxes.py / single_drone_fpp_path.py (rest).
"""
import numpy as np
from isaacsim.util.debug_draw import _debug_draw

BOX_COLORS = [(0.12, 0.47, 0.71, 1), (1.0, 0.5, 0.05, 1), (0.17, 0.63, 0.17, 1), (0.84, 0.15, 0.16, 1), (0.58, 0.4, 0.74, 1),
              (0.55, 0.34, 0.29, 1), (0.89, 0.47, 0.76, 1), (0.5, 0.5, 0.5, 1), (0.74, 0.74, 0.13, 1), (0.09, 0.75, 0.81, 1)]
ALL_BOX_WIDTH = 2.0                                # all free boxes (as view_map.py)
PATH_BOX_WIDTH = 3.0                               # boxes the path passes through (as view_path_boxes.py)
PATH_COLOR = (1.0, 0.0, 1.0, 1.0)                  # magenta: planned path
LINE_WIDTH = 5                                     # path + trail
PATH_STRIDE = 10                                   # draw every 10th path sample (0.1 s at dt 0.01)
JUNCTION_COLOR = (1.0, 1.0, 0.0, 1.0)              # yellow: transition points in the box overlaps
JUNCTION_SIZE = 25
START_COLOR, END_COLOR, END_SIZE = (0, 1, 0, 1), (1, 0, 0, 1), 20
TRAIL_COLOR = (31 / 255, 119 / 255, 180 / 255, 1)  # blue: flown path
TRAIL_MIN_STEP = 0.02                              # [m] new trail segment once the drone moved this far
ELL_RING_COLOR = (1.0, 0.85, 0.0, 1.0)             # yellow ring points
ELL_TIP_COLOR = (1.0, 0.0, 1.0, 1.0)               # magenta axis tips
N_RING = 60                                        # points per ring


def box_edges(l, u):
    """12 edges of box [l, u] as (start, end) point lists."""
    c = [np.array([x, y, z]) for x in (l[0], u[0]) for y in (l[1], u[1]) for z in (l[2], u[2])]
    pairs = [(i, j) for i in range(8) for j in range(i + 1, 8) if bin(i ^ j).count("1") == 1]  # differ in one coord
    return [tuple(c[i]) for i, _ in pairs], [tuple(c[j]) for _, j in pairs]


def ellipsoid_points(mu, Sigma, k, n=N_RING):
    """mu (3,) mean, Sigma (3,3) covariance, k sigma level -> lam, E, r, tips (6,3), rings (3n,3)"""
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


class Overlay:
    def __init__(self, L, U, path, show_path, show_path_boxes, show_all_boxes):
        """L, U free boxes of the map; path = loaded path npz or None. show_path_boxes also draws the path."""
        self.L, self.U, self.path = L, U, path
        self.show_path = bool(show_path or show_path_boxes) and path is not None
        self.show_path_boxes = bool(show_path_boxes) and path is not None
        self.show_all_boxes = bool(show_all_boxes)
        self.draw = _debug_draw.acquire_debug_draw_interface()
        self.trail_last = None

    def draw_static(self):
        """Clear all lines / points (old trail too), then draw the switched-on layers."""
        self.draw.clear_lines()
        self.draw.clear_points()
        self.trail_last = None
        if self.show_all_boxes:
            for n, (l, u) in enumerate(zip(self.L, self.U)):
                s, e = box_edges(l, u)
                self.draw.draw_lines(s, e, [BOX_COLORS[n % len(BOX_COLORS)]] * len(s), [ALL_BOX_WIDTH] * len(s))
        if self.show_path_boxes:
            for n, k in enumerate(self.path["box_ids"]):
                s, e = box_edges(self.L[k], self.U[k])
                self.draw.draw_lines(s, e, [BOX_COLORS[n % len(BOX_COLORS)]] * len(s), [PATH_BOX_WIDTH] * len(s))
        if self.show_path:
            p = self.path["p"][::PATH_STRIDE]
            self.draw.draw_lines([tuple(q) for q in p[:-1]], [tuple(q) for q in p[1:]],
                                 [PATH_COLOR] * (len(p) - 1), [LINE_WIDTH] * (len(p) - 1))
        self.draw_markers()

    def draw_markers(self):
        """Transition points + start / end (points; redrawn after every clear_points)."""
        if not self.show_path:
            return
        j = self.path["junctions"]
        if len(j):
            self.draw.draw_points([tuple(q) for q in j], [JUNCTION_COLOR] * len(j), [JUNCTION_SIZE] * len(j))
        p = self.path["p"]
        self.draw.draw_points([tuple(p[0]), tuple(p[-1])], [START_COLOR, END_COLOR], [END_SIZE, END_SIZE])

    def draw_ellipsoid(self, mu, Sigma, k):
        """Replace the points with markers + the k-sigma ellipsoid of N(mu, Sigma). Returns the half-axes r."""
        lam, E, r, tips, rings = ellipsoid_points(mu, Sigma, k)
        self.draw.clear_points()
        self.draw_markers()
        self.draw.draw_points([tuple(q) for q in rings], [ELL_RING_COLOR] * len(rings), [4] * len(rings))
        self.draw.draw_points([tuple(q) for q in tips], [ELL_TIP_COLOR] * len(tips), [12] * len(tips))
        return r

    def update_trail(self, q):
        q = np.array(q, dtype=float)
        if self.trail_last is None:
            self.trail_last = q
        elif np.linalg.norm(q - self.trail_last) >= TRAIL_MIN_STEP:
            self.draw.draw_lines([tuple(self.trail_last)], [tuple(q)], [TRAIL_COLOR], [LINE_WIDTH])
            self.trail_last = q
