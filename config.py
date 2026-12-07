"""All simulation settings in one place. Plain Python only: no Isaac/Pegasus imports here."""

# True -> load the full Isaac Sim editor UI (streamed over WebRTC); False -> default minimal app
GUI_MODE = False
GUI_EXPERIENCE = "/isaac-sim/apps/isaacsim.exp.full.streaming.kit"

# Which world run_sim.py builds: "arena" (flat floor + pillars below) or "warehouse" (WORLD_USD)
WORLD = "arena"

# --- Arena: indoor drone lab, centred on the origin (x, y in [-size/2, size/2]) ---
#   size  -> inner floor area [m]; floor = static slab with top at z=0, covering the room + walls
#   walls -> True: 4 static walls just outside the floor area, wall_height tall, wall_thickness thick
ARENA = {"size": [14, 14], "walls": True, "wall_height": 3.0, "wall_thickness": 0.2}

# Static pillars (colliders, no rigid body), spawned as /World/obstacles/obs_NN.
#   box:      center [x,y,z], size [sx,sy,sz], color = body; band_color = 2 white bands (visual only)
#   cylinder: center [x,y,z], size {"radius", "height"}, color
# Layout: >=1.91 m surface-to-surface between pillars, >=2.31 m from the drone start [0,0],
# >=1.7 m from the walls.
_BOX = {"type": "box", "size": [0.6, 0.6, 2.5], "color": [0.1, 0.3, 0.8], "band_color": [1.0, 1.0, 1.0]}
_CYL = {"type": "cylinder", "size": {"radius": 0.3, "height": 2.5}, "color": [1.0, 0.85, 0.0]}
OBSTACLES = [
    {**_BOX, "center": [-4.0, -4.0, 1.25]},
    {**_CYL, "center": [-1.0, -4.5, 1.25]},
    {**_BOX, "center": [2.5, -4.0, 1.25]},
    {**_CYL, "center": [5.0, -1.5, 1.25]},
    {**_CYL, "center": [-4.5, -0.5, 1.25]},
    {**_BOX, "center": [2.5, -1.0, 1.25]},
    {**_BOX, "center": [-2.0, 2.0, 1.25]},
    {**_CYL, "center": [1.0, 2.5, 1.25]},
    {**_BOX, "center": [4.0, 2.5, 1.25]},
    {**_CYL, "center": [-4.5, 4.5, 1.25]},
]

# Drones spawned in the arena: one drone at the origin. radius=0 -> the circle controller
# just holds (0, 0, altitude), i.e. take off and hover.
ARENA_DRONES = [
    {"name": "drone1", "start_pos": [0.0, 0.0, 0.07],
     "controller": {"radius": 0.0, "altitude": 1.5, "omega": 0.5}},
]

# --- Warehouse ---
# World to load (container path): our modified warehouse, saved from the Isaac GUI
WORLD_USD = "/isaac-sim/drone_ws/sim/worlds/warehouse_modified.usd"

# Axis-aligned boxes in world coordinates [x, y, z] (metres)
#   ROOM          -> the room we plan in
#   FLIGHT_REGION -> the part of the room drones may fly in (off the floor, below the roof);
#                    the obstacle scan keeps only colliders overlapping this box
ROOM = {"min": [-1.10, -7.97, 0.0], "max": [6.63, 22.11, 8.01]}
FLIGHT_REGION = {"min": [-1.10, -7.97, 0.3], "max": [6.63, 22.11, 7.5]}

# Voxel map (tools/build_map.py)
MAP_RES = 0.1        # voxel edge [m]
DRONE_PADDING = 0.5  # obstacles (and the region border) grown by this [m]: Iris half-span ~0.3-0.4 m + margin
MIN_BOX = 0.3        # free boxes thinner than this on any axis are dropped [m]

# Livestream port for the WebRTC client (the public IP is read from the PUBLIC_IP env var)
LIVESTREAM_PORT = 49100

# One entry per drone.
#   name       -> the drone appears in the stage as /World/<name>; also names its results file
#   start_pos  -> spawn position [x, y, z] in metres
#   controller -> CircleController settings: radius [m], altitude [m], omega (angular speed) [rad/s]
DRONES = [
    {
        "name": "drone1",
        "start_pos": [2.0, 0.0, 0.07],
        "controller": {"radius": 2.0, "altitude": 1.5, "omega": 0.5},
    },
    {
        "name": "drone2",
        "start_pos": [5.0, 0.0, 0.07],
        "controller": {"radius": 5.0, "altitude": 1.5, "omega": 0.5},
    },
]
