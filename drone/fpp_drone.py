"""One Iris flying an FPP path npz (planning/plan_path.py), for sim/main.py. Import only after SimulationApp has started.

FppPathController = InternalController whose trajectory is the path npz; position controller = sim_config.CONTROLLER
(nonlinear_controller / mpc), attitude loop = internal_controller.py. After T the reference holds the goal -> hover.

CONTROL USES SENSORS ONLY. Every physics step, before the control law:
    queued IMU / GPS readings -> vanilla KF (estimators/simple_kalman_filter.py, sim_config SENSORS / FILTER)
    p, v  (MPC / position loop) = KF mean
    R, w  (attitude loop)       = latest IMU orientation + gyro, FRD/NED -> FLU/ENU
The true state from Pegasus is kept apart (p_true, v_true) and used ONLY for scoring / display:
[TRK] true tracking error, [ELL] estimate error + NEES, the flown trail. It never reaches the controller.
KF prior = the planned start point (sim_config FILTER), not the true state.
Loop: teleport_to_start() on the frame the run ends, respawn() on the next frame (see respawn()).
"""
import numpy as np
from scipy.spatial.transform import Rotation
from omni.isaac.dynamic_control import _dynamic_control

from pegasus.simulator.params import ROBOTS
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
from pegasus.simulator.logic.sensors import IMU, GPS
from pegasus.simulator.logic.rotations import rot_FLU_to_FRD, rot_ENU_to_NED

from internal_controller import InternalController
import sim_config
from estimators import simple_kalman_filter as skf

DRONE_ID = 1
DRONE_PREFIX = "/World/quadrotor1"
KI = [0.5, 0.5, 0.5]                               # passed to InternalController (overrides sim_config.CONTROLLER Ki)
KR = [2.0, 2.0, 2.0]
HOLD_AT_GOAL = 2.0                                 # [s] hover at the goal after T before respawning (loop)


class FppPathController(InternalController):
    """InternalController whose trajectory is the FPP path npz (t, p, v, a, j) instead of a CSV.
    Rows become the 15-column CSV layout t, p, v, a, jerk, yaw (0), yaw_rate (0), time ascending.
    State for control comes from the sensors (KF mean + IMU attitude), see the module docstring."""

    def __init__(self, *args, kf_params, start, **kwargs):
        super().__init__(*args, **kwargs)
        self.sim_t = 0.0                          # [s] physics time since start (never reset)
        self.sensor_queue = []                    # [(sensor_type, data, t)], run through the KF at the next update()
        self.kf_params = kf_params
        self.start_point = np.array(start, dtype=float)   # not "start": that would hide Backend.start()
        self.reset_filter()
        self.p_true = np.zeros(3)                 # TRUE state: scoring / display only, never used for control
        self.v_true = np.zeros(3)
        self.true_error_over_time = []            # p_true - p_ref per control step (the real tracking error)

    def reset_filter(self):
        """KF restarts from the prior at the planned start point; no attitude until the next IMU reading."""
        self.sensor_queue = []
        self.belief = skf.init_belief(sim_config.FILTER["prior"], self.start_point, self.kf_params, t0=self.sim_t)
        self.last_imu = None

    def update_state(self, state):
        """Pegasus true state. Stored for scoring only; self.p / v / R / w are NOT set from it."""
        self.p_true = np.array(state.position, dtype=float)
        self.v_true = np.array(state.linear_velocity, dtype=float)

    def update_sensor(self, sensor_type, data):
        self.sensor_queue.append((sensor_type, data, self.sim_t))   # update() already advanced sim_t this step

    def estimate_state(self):
        """Queued readings -> KF; p, v = KF mean; R, w = latest IMU. False until the first IMU reading."""
        queue, self.sensor_queue = self.sensor_queue, []
        for sensor_type, data, t in queue:
            self.belief = skf.step(self.belief, sensor_type, data, t, self.kf_params)
            if sensor_type == "IMU":
                self.last_imu = data
        if self.last_imu is None:
            return False
        mu = self.belief["mu"][:, 0]
        self.p = mu[0:3].copy()
        self.v = mu[3:6].copy()
        # IMU orientation = FRD body relative to NED; controller wants FLU body relative to ENU (Pegasus imu.py inverse)
        self.R = rot_ENU_to_NED.inv() * Rotation.from_quat(self.last_imu["orientation"]) * rot_FLU_to_FRD.inv()
        self.w = rot_FLU_to_FRD.inv().apply(self.last_imu["angular_velocity"])   # gyro FRD -> FLU
        self.reveived_first_state = True
        return True

    def update(self, dt: float):
        self.sim_t += dt
        if not self.estimate_state():
            return
        super().update(dt)
        p_ref = self.reference(self.total_time)[0]
        self.true_error_over_time.append(self.p_true - p_ref)

    def read_trajectory_from_csv(self, file_name: str):
        d = np.load(file_name)
        n = len(d["t"])
        return np.column_stack([d["t"], d["p"], d["v"], d["a"], d["j"], np.zeros(n), np.zeros(n)])


class FppDrone:
    def __init__(self, path_npz, gps_origin):
        """path_npz: path file; gps_origin = (lat, lon, alt) of the world origin (PegasusInterface). IMU + GPS + KF always on."""
        path = np.load(path_npz)
        self.start = np.array(path["p"][0], dtype=float)
        self.T = float(path["t"][-1])
        self.lap = 1
        self.print_next = 0.0

        config = MultirotorConfig()
        config.sensors = [IMU(sim_config.SENSORS[DRONE_ID]["IMU"]), GPS(sim_config.SENSORS[DRONE_ID]["GPS"])]
        kf_params = skf.make_params(sim_config.SENSORS[DRONE_ID]["IMU"], sim_config.SENSORS[DRONE_ID]["GPS"], gps_origin)
        self.ctrl = FppPathController(trajectory_file=path_npz, results_file=None, Ki=KI, Kr=KR,
                                      kf_params=kf_params, start=self.start)
        config.backends = [self.ctrl]
        Multirotor(DRONE_PREFIX, ROBOTS["Iris"], DRONE_ID, list(self.start),
                   Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(), config=config)

    @property
    def p_true(self):
        """TRUE position: scoring / display only."""
        return self.ctrl.p_true.copy()

    @property
    def has_state(self):
        return self.ctrl.reveived_first_state     # (Pegasus spelling) set once the first IMU reading arrived

    def run_done(self):
        """True once the path is flown and the goal hover (HOLD_AT_GOAL) is over."""
        return self.ctrl.total_time >= self.T + HOLD_AT_GOAL

    def position_belief(self):
        """(mu, Sigma) of the KF position (the controller's own estimate)."""
        return skf.position_belief(self.ctrl.belief)

    def teleport_to_start(self):
        """Put the drone at the path start, level, at rest."""
        dc = _dynamic_control.acquire_dynamic_control_interface()
        body = dc.get_rigid_body(DRONE_PREFIX + "/body")
        dc.set_rigid_body_pose(body, _dynamic_control.Transform(tuple(self.start), (0.0, 0.0, 0.0, 1.0)))
        dc.set_rigid_body_linear_velocity(body, (0.0, 0.0, 0.0))
        dc.set_rigid_body_angular_velocity(body, (0.0, 0.0, 0.0))

    def respawn(self):
        """Second half of the respawn, one rendered frame after the first teleport: the controller state has
        caught up with the new pose by then (on the teleport frame it still reads the old goal position, which
        made the MPC kick at full accel for one solve). Teleport again (removes the few ms of drift) and restart
        the reference from t = 0."""
        self.teleport_to_start()
        self.ctrl.reset_statistics()                    # total_time 0, index 0, error lists cleared
        pc = self.ctrl.position_controller              # forget the old run's controller memory
        if hasattr(pc, "int"):                          # PID integral (nonlinear_controller)
            pc.int = np.zeros(3)
        if hasattr(pc, "solved_once"):                  # MPC: held a_des / u_prev, force a solve next step
            pc.a_des = np.zeros(3)
            pc.solved_once = False

        self.ctrl.reset_filter()                        # KF restarts from the prior at the planned start point
        self.ctrl.true_error_over_time = []

        self.print_next = 0.0
        self.lap += 1
        print(f"[TRK] respawn at start {self.start} -> lap {self.lap}", flush=True)

    def print_tracking(self):
        """[TRK] once per second: true position (scoring), REAL tracking error |p_true - p_ref| over the last second,
        a_des, MPC solve time."""
        t = self.ctrl.total_time
        if t < self.print_next or not self.ctrl.true_error_over_time:
            return
        self.print_next = t + 1.0
        ep = np.linalg.norm(np.array(self.ctrl.true_error_over_time[-250:]), axis=1)   # last 1 s at 250 Hz
        pc = self.ctrl.position_controller
        solve = getattr(pc, "last_solve_time", None)
        print(f"[TRK] t = {t:6.2f} s  p_true = {np.round(self.ctrl.p_true, 2)}  |p_true - p_ref| last 1 s: mean {ep.mean():.3f} "
              f"max {ep.max():.3f} m  a_des = {np.round(getattr(pc, 'a_des', np.full(3, np.nan)), 2)}"
              + (f"  solve {1e3 * solve:.1f} ms" if solve else ""), flush=True)
