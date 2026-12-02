"""All simulation settings in one place. Plain Python only: no Isaac/Pegasus imports here."""

# Which world to load: a key of pegasus.simulator.params.SIMULATION_ENVIRONMENTS
ENVIRONMENT = "Warehouse"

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
]
