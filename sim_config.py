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
    "start_point": [12.0, -12.0, 3.0],
    "end_point": [-12.0, 12.0, 3.0],
}
