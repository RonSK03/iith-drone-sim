"""Spawning drones. Import only after SimulationApp has started."""
from scipy.spatial.transform import Rotation

from pegasus.simulator.params import ROBOTS
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig

from controllers.circle import CircleController


def spawn_drone(entry, vehicle_id, results_dir):
    """Spawn one Iris drone from a config.DRONES entry and attach its CircleController.

    vehicle_id must be unique per drone (0, 1, 2, ...).
    """
    # Build this drone's controller from its config; its statistics are saved
    # to results/<name>_statistics.npz when the sim stops.
    controller = CircleController(
        **entry["controller"],
        results_file=str(results_dir / f"{entry['name']}_statistics.npz"),
    )

    # Tell Pegasus to drive this vehicle with our controller
    config = MultirotorConfig()
    config.backends = [controller]

    # Create the drone in the stage at /World/<name>, upright (no rotation)
    return Multirotor(
        f"/World/{entry['name']}",
        ROBOTS["Iris"],
        vehicle_id,
        entry["start_pos"],
        Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(),
        config=config,
    )
