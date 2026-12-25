import copy

IMU = {
    "update_rate": 250.0,                                  # [Hz]
    "gyroscope": {                                         # Pegasus defaults (the filter does not use the gyro)
        "noise_density": 0.0003393695767766752,            # [rad/s/sqrt(Hz)] white noise
        "random_walk": 3.878509448876288e-05,              # [rad/s^2/sqrt(Hz)] bias drift
        "bias_correlation_time": 1.0e3,                    # [s]
        "turn_on_bias_sigma": 0.008726646259971648,        # [rad/s] (0.5 deg/s)
    },
    "accelerometer": {
        "noise_density": 0.1,                              # [m/s^2/sqrt(Hz)] white noise   (default 0.004)
        "random_walk": 0.0,                                # [m/s^3/sqrt(Hz)] bias drift    (default 0.006) -> off
        "bias_correlation_time": 300.0,                    # [s]                            (unused when bias is off)
        "turn_on_bias_sigma": 0.0,                         # [m/s^2] constant bias          (default 0.196) -> off
    },
}

GPS = {
    "update_rate": 2.0,                                    # [Hz]                           (default 250)
    "fix_type": 3,                                         # 3 = 3D fix
    "eph": 1.0,                                            # reported horizontal accuracy [m] (not used to add noise)
    "epv": 1.5,                                            # reported vertical accuracy [m] (not used to add noise)
    "sattelites_visible": 10,                              # (Pegasus spelling)
    "gps_xy_random_walk": 0.0,                             # [(m/s)/sqrt(Hz)] GPS bias drift (default 2.0) -> off
    "gps_z_random_walk": 0.0,                              #                                 (default 4.0) -> off
    "gps_xy_noise_density": 1.414,                         # [m/sqrt(Hz)] white noise -> sigma 1.0 m at 2 Hz (default 2.0e-4)
    "gps_z_noise_density": 2.121,                          # [m/sqrt(Hz)] white noise -> sigma 1.5 m at 2 Hz (default 4.0e-4)
    "gps_vxy_noise_density": 0.2,                          # [(m/s)/sqrt(Hz)] velocity noise (not used by the filter)
    "gps_vz_noise_density": 0.4,
    "gps_correlation_time": 60.0,                          # [s] bias decay (unused when bias is off)
}

# Per drone (drone id = Pegasus vehicle id). Copy the defaults, then override what differs.
SENSORS = {
    1: {"IMU": copy.deepcopy(IMU), "GPS": copy.deepcopy(GPS)},
    2: {"IMU": copy.deepcopy(IMU), "GPS": copy.deepcopy(GPS)},
}

FILTER = {
    "prior": {"p": "spawn", "v": [0.0, 0.0, 0.0], "std_v": 0.1},
}


ELLIPSOID = {
    "k_sigma": 3.0,
    "translucent_color": [0.6, 0.6, 0.6],   # RUN show_ellipse_translucent: grey see-through shell
    "translucent_opacity": 0.2,             # 0 = invisible, 1 = solid
}


# Map (mapping/voxel_map.py): obstacles and the map border are grown by padding [x, y, z] in metres (a box per
# obstacle, different margin per axis), so the free boxes are where the drone CENTRE may be.
# Value = max 3-sigma KF ellipsoid half-axes with the GPS/IMU settings above (K_SIGMA 3, GPS sigma 1.0 xy / 1.5 z,
# 2 Hz): 1.654 / 1.654 / 2.214 m; drone body not added. Re-run build_map.py after changing it.
MAPPING = {
    "padding": [1.65, 1.65, 2.21],
}


# Planned trajectory (planning/plan_path.py): drone centre [x, y, z] in metres, world frame.
# Must lie inside the free boxes of the map (>= MAPPING padding from walls/pillars on each axis).
# World scaled x2 on 2026-12-10 (28x28x6 m): points = 2x the old [6,-6,1.5] / [-6,6,1.5].
TRAJECTORY = {
    "start_point": [-12.0, -12.0, 3.0],      # other diagonal; previous: [12, -12, 3] -> [-12, 12, 3]
    "end_point": [12.0, 12.0, 3.0],
}


# Path settings, used by both planners (planning/plan_gcs.py and planning/plan_path.py).
PLANNING = {
    "T": 10.0,                 # [s] total flight time
    "alpha": [0, 0, 1],        # cost weights on |velocity|^2, |accel|^2, |jerk|^2 -> minimum jerk
    "dt": 0.01,                # [s] sampling step of the saved trajectory
}


# IRIS free sets (mapping/iris_sets.py), used by RUN["show_all_sets"] and by planner "gcs". New seeds (in no obstacle, in no set) are
# picked until this much is covered. Changing a value here or the map grows the sets again at the next start.
IRIS = {
    "coverage": 0.99,          # stop when this fraction of the free space is in a set (and all sets are connected)
    "max_sets": 100,           # stop here at the latest
}


# How the IRIS sets look in the viewer (viewer/sets_view.py), used when RUN["show_all_sets"] is on.
IRIS_VIEW = {
    "opacity": 0.15,           # 0 = edges only, 1 = solid
}


# GCS planner (planning/plan_gcs.py), used when RUN["planner"] = "gcs".
GCS = {
    "max_rounded_paths": 1000, # candidate set sequences tried after the convex relaxation; the shortest one wins (10 missed
                               # the best route: 41.4 instead of 38.0 m)
    "time_iterations": 30,     # max iterations when optimising how T is split over the pieces
}


# Worlds: file worlds/<name>.usd. Per world:
#   region  box scanned for the map [m] (mapping/voxel_map.py); its border counts as a wall
#   camera  starting view of the stream: eye -> target [m] (move it with the mouse afterwards)
WORLDS = {
    "single_drone_test_world": {                                    # 28 x 28 x 6 m arena (scaled x2)
        "region": {"min": [-14.0, -14.0, 0.0], "max": [14.0, 14.0, 6.0]},
        "camera": {"eye": [20.0, -20.0, 20.0], "target": [0.0, 0.0, 2.0]},
    },
    "warehouse_modified": {                                         # room 7.7 x 30 x 8 m (old FLIGHT_REGION, 2026-12-04)
        "region": {"min": [-1.10, -7.97, 0.3], "max": [6.63, 22.11, 7.5]},
        "camera": {"eye": [16.0, -14.0, 14.0], "target": [2.77, 7.07, 3.0]},   # from above the -y/+x corner -> room centre
    },
}


# What main.py runs. World map results/map_<world>.npz is built only if it does not exist yet
# (delete it to rebuild, e.g. after changing MAPPING padding). The path is re-planned every run.
RUN = {
    "world": "single_drone_test_world",   # a WORLDS key -> worlds/<world>.usd + its region + camera
    "planner": "gcs",                    # "gcs" (IRIS sets), "fpp" (boxes) or None (no path; then no path view and no drone)
    # viewer
    "show_path": True,                     # planned path + transition points + start / end
    "show_both_paths": False,             # GCS path (magenta) AND FPP path (black); the drone flies the one in "planner"
    "show_path_boxes": True,               # the path AND the free sets (IRIS sets / boxes) it passes through; both paths: each with its own, in its colour
    "show_all_boxes": False,               # every free box of the map (can be combined with the others)
    "show_all_sets": False,               # every IRIS set of the map + its seed (white dot); needs no planner
    # drone
    "run_drone": True,                     # spawn the Iris and fly the path; False = view only, physics not played
    "show_ellipse_points": False,         # KF ellipsoid as yellow ring points + magenta axis tips; needs run_drone
    "show_ellipse_translucent": True,      # KF ellipsoid as a see-through shell (ELLIPSOID colour / opacity); needs run_drone
    "show_trail": True,                    # flown trail (blue); needs run_drone
    "loop": True,                          # after hovering at the goal, respawn at the start and fly again; needs run_drone
}


# Position controller used by internal_controller.py (same for all drones).
# "controller" = file name in controllers/ without .py ("nonlinear_controller", later "mpc").
# Kp/Kd/Ki = nonlinear_controller gains (old NonlinearController defaults). A Kp/Kd/Ki passed to
# InternalController(...) overrides these (drone/fpp_drone.py passes Ki=[0.5, 0.5, 0.5]).
CONTROLLER = {
    "controller": "mpc",
    "Kp": [10.0, 10.0, 10.0],
    "Kd": [8.5, 8.5, 8.5],
    "Ki": [1.5, 1.5, 1.5],
}


# MPC position controller (controllers/mpc.py), used when CONTROLLER["controller"] = "mpc". All values [x, y, z].
# Model: double integrator x = [p; v], u = a_des (no gravity), step "dt". Every value must be set (None -> error at start).
# "use": True/False switches a penalty/constraint on/off; its weight/limits are only needed when it is on.
MPC = {
    "horizon": 25,                   # N steps -> 25 * 0.04 = 1.0 s look-ahead
    "dt": 0.04,                      # [s] MPC step h (= 10 physics steps)
    "solve_every": 5,                # re-solve every 5 physics steps (250 Hz physics -> 50 Hz MPC); a_des held between
    "solver": "CLARABEL",            # not OSQP: Isaac bundles osqp 0.6.7 (core_archive), clashes with pylibs cvxpy
    "penalties": {                   # weight = diagonal of the weight matrix
        "stage_position":    {"use": True,  "weight": [10.0, 10.0, 10.0]},   # Q_p, k = 1..N-1
        "stage_velocity":    {"use": True,  "weight": [1.0, 1.0, 1.0]},      # Q_v, k = 1..N-1
        "terminal_position": {"use": True,  "weight": [50.0, 50.0, 50.0]},   # P_p = 5 x Q_p, k = N
        "terminal_velocity": {"use": True,  "weight": [5.0, 5.0, 5.0]},    # P_v = 5 x Q_v, k = N
        "input":             {"use": True,  "weight": [0.1, 0.1, 0.1]},      # R      effort: u^T R u (0.01 -> y oscillation, 0.1 -> clean 9-14 cm, live 2026-12-12)
        "input_deviation":   {"use": False, "weight": None},                 # R_ref  feed-forward: (u - a_ref)^T R_ref (u - a_ref)
        "input_rate":        {"use": False, "weight": None},                 # R_du   (u_k - u_{k-1})^T R_du (u_k - u_{k-1})
    },
    "constraints": {
        # Iris max thrust 4 * 8.549e-6 * 1100^2 = 41.4 N -> 27.6 m/s^2 at 1.5 kg. Top corner needs
        # sqrt(12^2 + 12^2 + (9.8 + 9.81)^2) = 25.9 m/s^2 < 27.6. z min -5.0 -> thrust always >= 4.81 m/s^2 (~0.5 g), so x/y
        # stay controllable (z min -9.8 = zero thrust made the drone lose control, 2026-12-12).
        "accel_limit":      {"use": True,  "min": [-12.0, -12.0, -5.0], "max": [12.0, 12.0, 9.8]},   # min_i <= u_i <= max_i [m/s^2]
        "velocity_limit":   {"use": False, "max": [12.0, 12.0, 12.0]},       # |v_i| <= max_i [m/s]; off: hard limit -> infeasible once exceeded
        "position_box":     {"use": False, "min": None, "max": None},        # min <= p <= max (FPP box L, U) [m]
        "accel_rate_limit": {"use": False, "max": None},                     # |u_k - u_{k-1}|_i <= max_i [m/s^2 per MPC step]
    },
}
