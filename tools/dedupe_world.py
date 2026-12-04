"""One-off edit of warehouse_modified.usd: deactivate full_warehouse's duplicate building structure
(PillarPartA pillar pairs + ceiling lamps) that sits inside config.ROOM, on top of warehouse_multiple_shelves.
Writes 'active = false' overs into the root layer (undo: set active back to true). Backup: warehouse_modified.orig.usd
"""
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import importlib.util
from pxr import Usd, UsdGeom
_s = importlib.util.spec_from_file_location("simconfig", "/isaac-sim/drone_ws/sim/config.py")
config = importlib.util.module_from_spec(_s); _s.loader.exec_module(config)

DUPLICATE_KINDS = ("SM_PillarPartA_9M", "SM_LampCeilingA")
stage = Usd.Stage.Open(config.WORLD_USD)
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
R = config.ROOM
off = []
for c in stage.GetPrimAtPath("/World/full_warehouse").GetChildren():
    if not c.GetName().startswith(DUPLICATE_KINDS):
        continue
    b = cache.ComputeWorldBound(c).ComputeAlignedRange()
    if not b.IsEmpty() and all(b.GetMin()[i] < R["max"][i] and b.GetMax()[i] > R["min"][i] for i in range(3)):
        off.append(c.GetPath())
for p in off:
    stage.GetPrimAtPath(p).SetActive(False)
    print("DEACTIVATED", p, flush=True)
stage.GetRootLayer().Save()
print("SAVED", len(off), flush=True)
app.close()
