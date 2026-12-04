"""Build the voxel map of config.FLIGHT_REGION from the world USD (no drones, no livestream).

Outputs (sim/results/):
  voxel_map.npz   occ (obstacles), occ_padded (obstacles grown by DRONE_PADDING), origin, res
  free_boxes.txt  free-space boxes for the drone CENTRE (from occ_padded), for the planner (min xyz | max xyz)
  map.png         top-down slices (black obstacle, grey padding) + side view, free boxes outlined at drone altitude
Run in the container:  /isaac-sim/python.sh tools/build_map.py
"""
import sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})

import importlib.util
import time
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from pxr import Usd

SIM = Path("/isaac-sim/drone_ws/sim")
sys.path.insert(0, str(SIM))
_s = importlib.util.spec_from_file_location("simconfig", SIM / "config.py")  # plain 'import config' hits cv2's config
config = importlib.util.module_from_spec(_s); _s.loader.exec_module(config)
from voxel_map import build_occupancy, free_boxes, pad  # noqa: E402

RES = config.MAP_RES
OUT = SIM / "results"
SLICE_Z = [0.5, 1.5, 3.0, 4.5, 6.0, 7.2]
DRONE_Z = 1.5

t0 = time.time()
stage = Usd.Stage.Open(config.WORLD_USD)
grid, stats = build_occupancy(stage, config.FLIGHT_REGION, RES)
t1 = time.time()
padded = pad(grid, config.DRONE_PADDING)
boxes, bstats = free_boxes(padded, config.MIN_BOX)
t2 = time.time()
free_pad = float(1 - padded.occ.mean())
print(f"[map] grid {grid.shape} res {RES} | {stats} | voxelize {t1-t0:.1f}s", flush=True)
print(f"[map] padding {config.DRONE_PADDING} m -> free {free_pad:.1%} | boxes {bstats} | {t2-t1:.1f}s", flush=True)

OUT.mkdir(exist_ok=True)
np.savez_compressed(OUT / "voxel_map.npz", occ=grid.occ, occ_padded=padded.occ, origin=grid.origin, res=grid.res,
                    padding=config.DRONE_PADDING)
with open(OUT / "free_boxes.txt", "w") as f:
    f.write(f"# {len(boxes)} free boxes for the drone centre in FLIGHT_REGION {config.FLIGHT_REGION}\n"
            f"# res {RES} m, obstacles padded {config.DRONE_PADDING} m, min box {config.MIN_BOX} m, {bstats}\n# min xyz | max xyz\n")
    for lo, hi in boxes:
        f.write(f"{np.round(lo, 3).tolist()} | {np.round(hi, 3).tolist()}\n")

# ---- PNG: room is long in y, so y is horizontal ----
lo, res = grid.origin, grid.res
hi = lo + np.array(grid.shape) * res
ext_xy = [lo[1], hi[1], lo[0], hi[0]]  # imshow extent: (y horizontal, x vertical)
fig, axes = plt.subplots(len(SLICE_Z) + 1, 1, figsize=(16, 2.6 * (len(SLICE_Z) + 1)))
for ax, z in zip(axes, SLICE_Z):
    k = int((z - lo[2]) / res)
    img = 0.35 * padded.occ[:, :, k] + 0.65 * grid.occ[:, :, k]  # grey = padding, black = obstacle
    ax.imshow(img, origin="lower", extent=ext_xy, cmap="Greys", vmin=0, vmax=1, interpolation="nearest")
    ax.set_title(f"top view, slice z = {z} m   (black = obstacle, grey = {config.DRONE_PADDING} m padding)", fontsize=9)
    ax.set_ylabel("x (m)")
    if z == DRONE_Z:  # outline the free boxes that cross drone altitude
        for blo, bhi in boxes:
            if blo[2] <= z < bhi[2]:
                ax.add_patch(Rectangle((blo[1], blo[0]), bhi[1] - blo[1], bhi[0] - blo[0], fill=False, lw=0.3, ec="tab:blue"))
        ax.set_title(f"top view, slice z = {z} m (drone altitude): black obstacle, grey padding, blue free boxes", fontsize=9)
side = grid.occ.mean(axis=0).T  # fraction of occupied voxels along x -> (z, y)
ax = axes[-1]
ax.imshow(side, origin="lower", extent=[lo[1], hi[1], lo[2], hi[2]], cmap="Greys", vmin=0, vmax=1, aspect="auto")
ax.set_title("side view: fraction of x-depth occupied (black = solid across the room)", fontsize=9)
ax.set_ylabel("z (m)"); ax.set_xlabel("y (m)")
fig.suptitle(f"Voxel map, res {res} m: free {stats['free_fraction']:.1%} raw, {free_pad:.1%} after {config.DRONE_PADDING} m padding, "
             f"{len(boxes)} free boxes (min {config.MIN_BOX} m)")
fig.tight_layout()
fig.savefig(OUT / "map.png", dpi=110)
print("[map] wrote voxel_map.npz, free_boxes.txt, map.png", flush=True)
app.close()
