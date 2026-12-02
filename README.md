# sim

Drone simulation on Isaac Sim 5.1 + Pegasus Simulator (imported as a library, not modified).
Currently: Warehouse world, one Iris drone circling forever, headless with WebRTC livestream.

## Files
- `run_sim.py` - start app + livestream, load world, spawn drones, main loop
- `config.py` - all settings (environment, drones, circle parameters)
- `spawn.py` - `spawn_drone()`: one drone + its controller from a config entry
- `controllers/circle.py` - `CircleController` (endless circle)
- `results/` - per-drone statistics `.npz`, written when the sim stops

## Run (inside the Isaac container)
Once per container session, install Pegasus:

    export ISAACSIM_PATH=/isaac-sim
    cd /isaac-sim/drone_ws/PegasusSimulator/extensions && /isaac-sim/python.sh -m pip install --editable pegasus.simulator

Then:

    export PUBLIC_IP=$(curl -s ifconfig.me)
    /isaac-sim/python.sh /isaac-sim/drone_ws/sim/run_sim.py

Connect the WebRTC client to `$PUBLIC_IP` (port 49100).
