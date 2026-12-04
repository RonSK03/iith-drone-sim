"""All simulation settings in one place. Plain Python only: no Isaac/Pegasus imports here."""

# True -> load the full Isaac Sim editor UI (streamed over WebRTC); False -> default minimal app
GUI_MODE = False
GUI_EXPERIENCE = "/isaac-sim/apps/isaacsim.exp.full.streaming.kit"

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
