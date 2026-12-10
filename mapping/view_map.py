"""Live check of a saved map: open the world in the stream and draw its free boxes (L, U) as wireframes,
plus the planned path (results/path_<world>.npz from planning/plan_path.py) if it exists.

Physics is NOT played (static view of the world as saved). Run in the container:
    cd /tmp && PUBLIC_IP=<ip> /isaac-sim/python.sh -B /isaac-sim/drone_ws/sim/mapping/view_map.py [world.usd]
Needs results/map_<world>.npz from build_map.py.
"""
import os
import sys

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True, "hide_ui": False, "width": 1280, "height": 720, "renderer": "RaytracedLighting"})
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
simulation_app.set_setting("/app/window/drawMouse", True)
simulation_app.set_setting("/app/livestream/publicEndpointAddress", os.environ["PUBLIC_IP"])
simulation_app.set_setting("/app/livestream/port", 49100)
enable_extension("omni.services.livestream.nvcf")

import numpy as np  # noqa: E402
from isaacsim.core.utils.stage import open_stage  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from isaacsim.util.debug_draw import _debug_draw  # noqa: E402

MAPPING_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_ROOT = os.path.dirname(MAPPING_DIR)
sys.path.insert(0, MAPPING_DIR)
import voxel_map as vm  # noqa: E402

COLORS = [(0.12, 0.47, 0.71, 1), (1.0, 0.5, 0.05, 1), (0.17, 0.63, 0.17, 1), (0.84, 0.15, 0.16, 1), (0.58, 0.4, 0.74, 1),
          (0.55, 0.34, 0.29, 1), (0.89, 0.47, 0.76, 1), (0.5, 0.5, 0.5, 1), (0.74, 0.74, 0.13, 1), (0.09, 0.75, 0.81, 1)]
LINE_WIDTH = 2.0
PATH_COLOR = (1.0, 0.0, 1.0, 1.0)  # magenta planned path
PATH_WIDTH = 5.0


def box_edges(l, u):
    """12 edges of box [l, u] as (start, end) point lists."""
    c = [np.array([x, y, z]) for x in (l[0], u[0]) for y in (l[1], u[1]) for z in (l[2], u[2])]
    pairs = [(i, j) for i in range(8) for j in range(i + 1, 8) if bin(i ^ j).count("1") == 1]  # differ in one coord
    return [tuple(c[i]) for i, _ in pairs], [tuple(c[j]) for _, j in pairs]


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]  # skip Kit options like --/app/livestream/...
    world = os.path.abspath(args[0]) if args else os.path.join(SIM_ROOT, "worlds", "single_drone_test_world.usd")
    name = os.path.splitext(os.path.basename(world))[0]
    L, U, meta = vm.load_map(os.path.join(SIM_ROOT, "results", f"map_{name}.npz"))
    print(f"[VIEW] {name}: {len(L)} boxes, padding {meta['padding']} m", flush=True)

    if not open_stage(world):
        raise RuntimeError(f"could not open {world}")
    for _ in range(10):  # let the stage + viewport settle before drawing / moving the camera
        simulation_app.update()
    set_camera_view(eye=np.array([20.0, -20.0, 20.0]), target=np.array([0.0, 0.0, 2.0]))  # sized for the 28 m (x2) world

    draw = _debug_draw.acquire_debug_draw_interface()
    draw.clear_lines()
    for n, (l, u) in enumerate(zip(L, U)):
        s, e = box_edges(l, u)
        draw.draw_lines(s, e, [COLORS[n % len(COLORS)]] * len(s), [LINE_WIDTH] * len(s))
    print(f"[VIEW] drew {len(L)} boxes ({12 * len(L)} lines)", flush=True)

    # Planned path from planning/plan_path.py, if there is one: line through the samples + start/end points
    path_npz = os.path.join(SIM_ROOT, "results", f"path_{name}.npz")
    if os.path.exists(path_npz):
        p = np.load(path_npz)["p"][::10]  # every 10th sample (0.1 s at DT = 0.01) is plenty for a line
        draw.draw_lines([tuple(q) for q in p[:-1]], [tuple(q) for q in p[1:]],
                        [PATH_COLOR] * (len(p) - 1), [PATH_WIDTH] * (len(p) - 1))
        draw.draw_points([tuple(p[0]), tuple(p[-1])], [(0, 1, 0, 1), (1, 0, 0, 1)], [20, 20])  # start green, end red
        print(f"[VIEW] drew path {path_npz}: {len(p)} points, start {p[0].round(2)} -> end {p[-1].round(2)}", flush=True)
    print("[VIEW] streaming; stop the process to quit.", flush=True)

    while simulation_app.is_running():
        simulation_app.update()


if __name__ == "__main__":
    try:
        main()
    except Exception:
        import traceback
        traceback.print_exc()  # print before close(): Kit exits the process and the traceback would be lost
        sys.stdout.flush(); sys.stderr.flush()
    finally:
        simulation_app.close()
