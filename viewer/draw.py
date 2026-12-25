"""Debug-draw overlays for sim/main.py (isaacsim.util.debug_draw). Import only after SimulationApp has started.

Overlay(sets, path, show_path, show_path_boxes, all_sets, seeds):
    draw_static()            clear everything, draw the switched-on static layers (all boxes / path boxes / path)
    draw_ellipsoid_points(tips, rings)   clear points, redraw the markers + ellipsoid rings / axis tips
    update_trail(p)          add a trail segment once the drone moved TRAIL_MIN_STEP
TranslucentEllipsoid(color, opacity): a see-through sphere prim (/World/kf_ellipsoid, visual only: no collider, no
shadow) placed every frame from the 6 axis tips: centre = midpoint, half-axes = tip - centre -> scale / rotate / move.
Lines = boxes, path, trail; points = transition / start / end markers, ellipsoid. clear_points() also removes the markers,
so they are redrawn with every ellipsoid frame.
"""
import carb
import numpy as np
import omni.kit.commands
from pxr import Gf, Sdf, UsdGeom, UsdShade
from scipy.spatial.transform import Rotation
from isaacsim.core.utils.stage import get_current_stage
from isaacsim.util.debug_draw import _debug_draw

BOX_COLORS = [(0.12, 0.47, 0.71, 1), (1.0, 0.5, 0.05, 1), (0.17, 0.63, 0.17, 1), (0.84, 0.15, 0.16, 1), (0.58, 0.4, 0.74, 1),
              (0.55, 0.34, 0.29, 1), (0.89, 0.47, 0.76, 1), (0.5, 0.5, 0.5, 1), (0.74, 0.74, 0.13, 1), (0.09, 0.75, 0.81, 1)]
ALL_BOX_WIDTH = 2.0                                # all free boxes
PATH_BOX_WIDTH = 3.0                               # boxes the path passes through
# planned path, one colour per planner (none of the BOX_COLORS)
PATH_COLORS = {"gcs": (1.0, 0.0, 1.0, 1.0), "fpp": (0.0, 0.0, 0.0, 1.0)}   # magenta, black
LINE_WIDTH = 5                                     # path + trail
PATH_STRIDE = 10                                   # draw every 10th path sample (0.1 s at dt 0.01)
JUNCTION_COLOR = (1.0, 1.0, 0.0, 1.0)              # yellow: transition points in the box overlaps
JUNCTION_SIZE = 25
SEED_COLOR, SEED_SIZE = (1.0, 1.0, 1.0, 1.0), 12   # white: IRIS seeds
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
    def __init__(self, sets, path, show_path, show_path_boxes, all_sets, seeds=None, planner="gcs", other_paths=None):
        """planner = who made path (its colour); other_paths = {planner: path npz} drawn as extra lines.
        seeds = points to mark white (IRIS seeds of the sets that are drawn). sets = {planner: the free sets its path box_ids point into}
        ("fpp": boxes, "gcs": IRIS sets), all_sets = the ones to draw always; each set = its edges (starts, ends). path = loaded path npz or None. show_path_boxes also draws the path."""
        self.sets, self.path = sets, path
        self.planner, self.other_paths = planner, other_paths or {}
        self.show_path = bool(show_path or show_path_boxes) and path is not None
        self.show_path_boxes = bool(show_path_boxes) and path is not None
        self.all_sets = all_sets
        self.seeds = [] if seeds is None else [tuple(map(float, q)) for q in seeds]
        self.draw = _debug_draw.acquire_debug_draw_interface()
        self.trail_last = None

    def paths(self):
        """(planner, path) of every path shown, the main one last (on top)."""
        return [*self.other_paths.items(), (self.planner, self.path)]

    def draw_static(self):
        """Clear all lines / points (old trail too), then draw the switched-on layers."""
        self.draw.clear_lines()
        self.draw.clear_points()
        self.trail_last = None
        for n, (s, e) in enumerate(self.all_sets):
            self.draw.draw_lines(s, e, [BOX_COLORS[n % len(BOX_COLORS)]] * len(s), [ALL_BOX_WIDTH] * len(s))
        if self.show_path_boxes:
            for name, path in self.paths():
                for n, k in enumerate(path["box_ids"]):
                    s, e = self.sets[name][k]
                    # two paths: boxes in the colour of their path; one path: a colour per box
                    color = PATH_COLORS[name] if self.other_paths else BOX_COLORS[n % len(BOX_COLORS)]
                    self.draw.draw_lines(s, e, [color] * len(s), [PATH_BOX_WIDTH] * len(s))
        if self.show_path:
            for name, path in self.paths():
                p = path["p"][::PATH_STRIDE]
                self.draw.draw_lines([tuple(q) for q in p[:-1]], [tuple(q) for q in p[1:]],
                                     [PATH_COLORS[name]] * (len(p) - 1), [LINE_WIDTH] * (len(p) - 1))
        self.draw_markers()

    def draw_markers(self):
        """Transition points + start / end + IRIS seeds (points; redrawn after every clear_points)."""
        if self.seeds:
            self.draw.draw_points(self.seeds, [SEED_COLOR] * len(self.seeds), [SEED_SIZE] * len(self.seeds))
        if not self.show_path:
            return
        for _, path in self.paths():
            j = path["junctions"]
            if len(j):
                self.draw.draw_points([tuple(q) for q in j], [JUNCTION_COLOR] * len(j), [JUNCTION_SIZE] * len(j))
        p = self.path["p"]
        self.draw.draw_points([tuple(p[0]), tuple(p[-1])], [START_COLOR, END_COLOR], [END_SIZE, END_SIZE])

    def draw_ellipsoid_points(self, tips, rings):
        """Replace the points with markers + the ellipsoid rings (yellow) and 6 axis tips (magenta)."""
        self.draw.clear_points()
        self.draw_markers()
        self.draw.draw_points([tuple(q) for q in rings], [ELL_RING_COLOR] * len(rings), [4] * len(rings))
        self.draw.draw_points([tuple(q) for q in tips], [ELL_TIP_COLOR] * len(tips), [12] * len(tips))

    def update_trail(self, q):
        q = np.array(q, dtype=float)
        if self.trail_last is None:
            self.trail_last = q
        elif np.linalg.norm(q - self.trail_last) >= TRAIL_MIN_STEP:
            self.draw.draw_lines([tuple(self.trail_last)], [tuple(q)], [TRAIL_COLOR], [LINE_WIDTH])
            self.trail_last = q


class TranslucentEllipsoid:
    """See-through ellipsoid = unit sphere prim, scaled / rotated / moved each frame from the 6 axis tips.
    Visual only (no collider, casts no shadow); hidden until the first update()."""
    PATH = "/World/kf_ellipsoid"
    MATERIAL = "/World/Looks/kf_ellipsoid_material"

    def __init__(self, color, opacity):
        # RTX real-time renders material opacity as a hard cutout unless fractional cutout opacity is on
        carb.settings.get_settings().set("/rtx/raytracing/fractionalCutoutOpacity", True)
        stage = get_current_stage()
        sphere = UsdGeom.Sphere.Define(stage, self.PATH)
        sphere.CreateRadiusAttr(1.0)
        self.prim = sphere.GetPrim()
        self.prim.CreateAttribute("primvars:doNotCastShadows", Sdf.ValueTypeNames.Bool).Set(True)
        xf = UsdGeom.Xformable(self.prim)
        xf.ClearXformOpOrder()
        self.op_t = xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
        self.op_o = xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
        self.op_s = xf.AddScaleOp(UsdGeom.XformOp.PrecisionDouble)
        UsdGeom.Imageable(self.prim).MakeInvisible()

        omni.kit.commands.execute("CreateMdlMaterialPrim", mtl_url="OmniPBR.mdl", mtl_name="OmniPBR",
                                  mtl_path=self.MATERIAL, select_new_prim=False)
        mat_prim = stage.GetPrimAtPath(self.MATERIAL)
        shader = next(UsdShade.Shader(c) for c in mat_prim.GetChildren() if c.IsA(UsdShade.Shader))
        shader.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*[float(c) for c in color]))
        shader.CreateInput("enable_opacity", Sdf.ValueTypeNames.Bool).Set(True)
        shader.CreateInput("opacity_constant", Sdf.ValueTypeNames.Float).Set(float(opacity))
        UsdShade.MaterialBindingAPI.Apply(self.prim).Bind(UsdShade.Material(mat_prim), UsdShade.Tokens.strongerThanDescendants)
        self.visible = False

    def update(self, tips):
        """tips (6,3) = mu +- r_i E_i in pairs -> centre, half-axis lengths, rotation (columns = axis directions)."""
        tips = np.asarray(tips, dtype=float)
        centre = 0.5 * (tips[0] + tips[1])
        axes = np.array([tips[2 * i] - centre for i in range(3)]).T      # columns = half-axis vectors
        r = np.linalg.norm(axes, axis=0)
        E = axes / np.maximum(r, 1e-9)
        if np.linalg.det(E) < 0:                                         # make it a proper rotation
            E[:, 2] = -E[:, 2]
        x, y, z, w = Rotation.from_matrix(E).as_quat()
        self.op_t.Set(Gf.Vec3d(*centre))
        self.op_o.Set(Gf.Quatd(float(w), Gf.Vec3d(float(x), float(y), float(z))))
        self.op_s.Set(Gf.Vec3d(*r))
        if not self.visible:
            UsdGeom.Imageable(self.prim).MakeVisible()
            self.visible = True
