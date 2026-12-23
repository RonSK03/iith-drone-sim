"""IRIS sets (mapping/iris_sets.py) in the 3D view: every set a see-through coloured solid. Import only after SimulationApp has started.

SetFaces(sets, ids, opacity): one mesh prim per set under /World/iris_sets (visual only: no collider, no shadow). Colour of
set n = BOX_COLORS[n % 10], the same as its edges in viewer/draw.py. Hide / show single sets in the Stage panel (eye icon).
"""
import carb
import numpy as np
import omni.kit.commands
from pxr import Gf, Sdf, UsdGeom, UsdShade
from isaacsim.core.utils.stage import get_current_stage

import iris_sets
from viewer.draw import BOX_COLORS

ROOT = "/World/iris_sets"


def set_edges(sets):
    """Edges of every set as (starts, ends) point lists, the format viewer/draw.py Overlay takes."""
    return [([tuple(q) for q in s], [tuple(q) for q in e]) for s, e in (iris_sets.edges(A, b) for A, b in sets)]


def faces(A, b):
    """Polytope {A x <= b} -> (vertices (n, 3), one list of vertex ids per face, counter-clockwise from outside)."""
    V = np.concatenate(iris_sets.edges(A, b))
    V = V[np.unique(np.round(V, 5), axis=0, return_index=True)[1]]
    out = []
    for a, c in zip(A, b):
        ids = np.flatnonzero(np.abs(V @ a - c) < 1e-4)
        if len(ids) < 3:
            continue
        u = np.cross(a, np.eye(3)[np.argmin(np.abs(a))])
        u /= np.linalg.norm(u)
        q = V[ids] - V[ids].mean(axis=0)
        out.append(ids[np.argsort(np.arctan2(q @ np.cross(a, u), q @ u))].tolist())
    return V, out


class SetFaces:
    def __init__(self, sets, ids, opacity):
        # RTX real-time renders material opacity as a hard cutout unless fractional cutout opacity is on
        carb.settings.get_settings().set("/rtx/raytracing/fractionalCutoutOpacity", True)
        self.stage, self.opacity, self.materials = get_current_stage(), float(opacity), {}
        UsdGeom.Xform.Define(self.stage, ROOT)
        for n in ids:
            V, F = faces(*sets[n])
            mesh = UsdGeom.Mesh.Define(self.stage, f"{ROOT}/set_{n:03d}")
            mesh.CreatePointsAttr([Gf.Vec3f(*map(float, v)) for v in V])
            mesh.CreateFaceVertexCountsAttr([len(f) for f in F])
            mesh.CreateFaceVertexIndicesAttr([i for f in F for i in f])
            mesh.CreateExtentAttr([Gf.Vec3f(*map(float, V.min(axis=0))), Gf.Vec3f(*map(float, V.max(axis=0)))])
            mesh.CreateSubdivisionSchemeAttr("none")
            mesh.CreateDoubleSidedAttr(True)
            prim = mesh.GetPrim()
            prim.CreateAttribute("primvars:doNotCastShadows", Sdf.ValueTypeNames.Bool).Set(True)
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(self.material(n % len(BOX_COLORS)))

    def material(self, c):
        if c not in self.materials:
            path = f"/World/Looks/iris_set_{c}"
            omni.kit.commands.execute("CreateMdlMaterialPrim", mtl_url="OmniPBR.mdl", mtl_name="OmniPBR",
                                      mtl_path=path, select_new_prim=False)
            prim = self.stage.GetPrimAtPath(path)
            shader = next(UsdShade.Shader(k) for k in prim.GetChildren() if k.IsA(UsdShade.Shader))
            shader.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*map(float, BOX_COLORS[c][:3])))
            shader.CreateInput("enable_opacity", Sdf.ValueTypeNames.Bool).Set(True)
            shader.CreateInput("opacity_constant", Sdf.ValueTypeNames.Float).Set(self.opacity)
            self.materials[c] = UsdShade.Material(prim)
        return self.materials[c]
