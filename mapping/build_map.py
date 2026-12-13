"""Scan a world's colliders -> free boxes L, U -> results/map_<world>.npz + results/map_<world>.png

Region = sim_config.WORLDS[<world>]["region"]; RES, MIN_BOX at the top of voxel_map.py; padding = sim_config.MAPPING["padding"].
Run in the container (headless, no stream):
    cd /tmp && /isaac-sim/python.sh -B /isaac-sim/drone_ws/sim/mapping/build_map.py [world.usd]
Default world: sim/worlds/single_drone_test_world.usd
"""
import os
import sys
import time

if __name__ == "__main__":  # run as a script: start the app here. Imported (e.g. by sim/main.py): the app already runs.
    from isaacsim import SimulationApp
    simulation_app = SimulationApp({"headless": True})

from isaacsim.core.utils.stage import get_current_stage, open_stage  # noqa: E402  (needs the app)

import numpy as np  # noqa: E402
import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

MAPPING_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_ROOT = os.path.dirname(MAPPING_DIR)
sys.path.insert(0, MAPPING_DIR)
import voxel_map as vm  # noqa: E402

N_PLOT_Z = 4  # top-down slices in the PNG, spread evenly over the height band where the drone centre is free


def plot_map(path, L, U, info, title):
    grid, padded = info["grid"], info["padded"]
    # 0 = free for the drone centre, 1 = padding zone, 2 = obstacle
    img = padded.occ.astype(int) + grid.occ.astype(int)
    o, r = grid.origin, grid.res
    ext = [o[0], o[0] + grid.shape[0] * r, o[1], o[1] + grid.shape[1] * r]
    cmap = matplotlib.colors.ListedColormap(["white", "#c8c8c8", "#202020"])
    ks = np.where((~padded.occ).any(axis=(0, 1)))[0]  # z layers with free space for the drone centre
    zs = np.linspace(o[2] + (ks.min() + 0.5) * r, o[2] + (ks.max() + 0.5) * r, N_PLOT_Z) if len(ks) else [o[2]] * N_PLOT_Z
    fig, axes = plt.subplots(2, 2, figsize=(12, 12))
    for ax, z in zip(axes.ravel(), np.round(zs, 2)):
        k = min(int((z - o[2]) / r), grid.shape[2] - 1)
        ax.imshow(img[:, :, k].T, origin="lower", extent=ext, cmap=cmap, vmin=0, vmax=2, interpolation="nearest")
        hit = [(l, u) for l, u in zip(L, U) if l[2] <= z <= u[2]]
        for i, (l, u) in enumerate(hit):
            ax.add_patch(Rectangle(l[:2], *(u[:2] - l[:2]), fill=False, lw=0.8, ec=plt.cm.tab10(i % 10)))
        ax.set_title(f"z = {z} m   ({len(hit)} boxes at this height)")
        ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_aspect("equal")
    fig.suptitle(title + "\nblack = obstacle, grey = padding (drone centre may not enter), "
                 "white = free, coloured outlines = free boxes", fontsize=11)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def build(name):
    """Scan the CURRENT stage (world <name> already open) -> free boxes -> results/map_<name>.npz + .png. Returns the npz path."""
    out_npz = os.path.join(SIM_ROOT, "results", f"map_{name}.npz")
    out_png = os.path.join(SIM_ROOT, "results", f"map_{name}.png")

    t0 = time.time()
    import sim_config
    if name not in sim_config.WORLDS:
        raise RuntimeError(f"[MAP] world {name!r} has no entry in sim_config.WORLDS (region)")
    L, U, info = vm.scan_free_boxes(get_current_stage(), region=sim_config.WORLDS[name]["region"])
    t_scan = time.time() - t0
    occ, box = info["occupancy"], info["boxes"]

    print(f"[MAP] settings: {info['settings']}", flush=True)
    print(f"[MAP] colliders mapped: {occ['colliders']}  (surface {occ['surface']}, solid box {occ['solid_box']})", flush=True)
    for p, lo, hi in occ["objects"]:
        size = np.subtract(hi, lo)
        print(f"        {p:45s} min {np.round(lo, 2)}  size {np.round(size, 2)}", flush=True)
    print(f"[MAP] skipped (rigid body, e.g. drones): {len(occ['skipped_rigid'])}  {sorted({p.split('/')[2] for p in occ['skipped_rigid']})}", flush=True)
    print(f"[MAP] enclosed pockets filled: {occ.get('enclosed_pockets', 0)}  ({occ.get('enclosed_voxels', 0)} voxels)", flush=True)
    print(f"[MAP] free before padding: {100 * occ['free_fraction']:.1f} %   "
          f"free for drone centre: {100 * (1 - info['padded'].occ.mean()):.1f} %", flush=True)
    print(f"[MAP] boxes: {box['cover']} cover -> {box['after_dedupe']} unique -> {box['after_min_size']} kept (>= {vm.MIN_BOX} m)", flush=True)
    print(f"[MAP] free space covered by boxes: {100 * box['free_covered']:.1f} %   connected groups: {box['components']}   "
          f"boxes collision free: {box['collision_free']}", flush=True)
    print(f"[MAP] scan time {t_scan:.1f} s", flush=True)

    vm.save_map(out_npz, L, U, info, world=name)
    L2, U2, meta = vm.load_map(out_npz)
    print(f"[MAP] saved {out_npz}  (reload ok: {np.array_equal(L, L2) and np.array_equal(U, U2)}, L/U shape {L2.shape})", flush=True)

    plot_map(out_png, L, U, info, f"{name}: {len(L)} free boxes, padding {vm.PADDING} m, voxel {vm.RES} m")
    print(f"[MAP] saved {out_png}", flush=True)
    return out_npz


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]  # skip Kit options like --/app/livestream/...
    world = os.path.abspath(args[0]) if args else os.path.join(SIM_ROOT, "worlds", "single_drone_test_world.usd")
    name = os.path.splitext(os.path.basename(world))[0]
    t0 = time.time()
    if not open_stage(world):
        raise RuntimeError(f"could not open {world}")
    print(f"[MAP] world {world} opened in {time.time() - t0:.1f} s", flush=True)
    build(name)


if __name__ == "__main__":
    try:
        main()
    except Exception:
        import traceback
        traceback.print_exc()  # print before close(): Kit exits the process and the traceback would be lost
        sys.stdout.flush(); sys.stderr.flush()
    finally:
        simulation_app.close()
