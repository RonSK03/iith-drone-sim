import numpy as np
from scipy.spatial.transform import Rotation
#DOES NOT ACCOUNT FOR BIAS CAN BE USED ONLY FOR VARIANCE TYPE NOISE
EARTH_RADIUS = 6353000.0
g = np.array([[0.0], [0.0], [-9.80665]])
I3, Z3 = np.eye(3), np.zeros((3, 3))


# ---------------- 1. sensor inputs -> u, z ----------------
def imu_to_u(imu):
    f_body = np.asarray(imu["linear_acceleration"], dtype=float)
    f_ned = Rotation.from_quat(imu["orientation"]).apply(f_body)
    f = np.array([[f_ned[1]], [f_ned[0]], [-f_ned[2]]])
    a = f + g
    u = a
    return u


def gps_to_z(gps, origin):
    lat0, lon0, alt0 = np.radians(origin[0]), np.radians(origin[1]), origin[2]
    lat, lon = np.radians(gps["latitude"]), np.radians(gps["longitude"])
    north = (np.cos(lat0) * np.sin(lat) - np.sin(lat0) * np.cos(lat) * np.cos(lon - lon0)) * EARTH_RADIUS
    east = (np.cos(lat) * np.sin(lon - lon0)) * EARTH_RADIUS
    up = gps["altitude"] - alt0
    z = np.array([[east], [north], [up]])
    return z


# ---------------- 2. model: A, B, C, Q, R ----------------
def dynamics_matrices(dt, sigma_a):
    A = np.block([[I3, dt * I3],          # A: new p = p + v dt,  new v = v
                  [Z3, I3]])              #    (I3 = 3x3 identity, Z3 = 3x3 zero matrix)
    B = np.vstack([0.5 * dt ** 2 * I3,    # B: linear dynamics  x_t+1 = A x_t + B u_t
                   dt * I3])              #    u_t adds 1/2 a dt^2 to p and a dt to v
    Q = sigma_a ** 2 * B @ B.T            # Q: accel noise enters the same way as u (G = B), Q = sigma_a^2 B B^T
    return A, B, Q


def measurement_matrices(sigma_gps):
    C = np.hstack([I3, Z3])
    R = np.diag(sigma_gps ** 2)
    return C, R


def make_params(imu_cfg, gps_cfg, gps_origin):
    dt_gps = 1.0 / gps_cfg["update_rate"]
    nd_xy = gps_cfg["gps_xy_noise_density"]
    nd_z = gps_cfg["gps_z_noise_density"]
    sigma_gps = np.array([nd_xy, nd_xy, nd_z]) * np.sqrt(dt_gps)
    return {
        "origin": tuple(gps_origin),
        "acc_noise_density": imu_cfg["accelerometer"]["noise_density"],
        "sigma_gps": sigma_gps,
    }


# ---------------- 3. initial belief: mu_0|0, P_0|0 ----------------
def init_belief(prior, spawn_pos, params, t0=0.0):
    p_0 = np.asarray(spawn_pos if prior["p"] == "spawn" else prior["p"], dtype=float).reshape(3, 1)
    v_0 = np.asarray(prior.get("v", [0.0, 0.0, 0.0]), dtype=float).reshape(3, 1)
    mu_00 = np.vstack([p_0, v_0])

    sigma_p = np.asarray(prior.get("std_p", params["sigma_gps"]), dtype=float) * np.ones(3)
    sigma_v = prior.get("std_v", 0.1)
    P_00 = np.block([[np.diag(sigma_p ** 2), Z3],
                     [Z3, sigma_v ** 2 * I3]])
    return {"mu": mu_00, "P": P_00, "t_last": float(t0)}


# ---------------- 4. predict: mu_t+1|t, P_t+1|t ----------------
def predict(mu_tt, P_tt, u_t, dt, params):
    sigma_a = params["acc_noise_density"] / np.sqrt(dt)
    A, B, Q = dynamics_matrices(dt, sigma_a)

    mu_t1t = A @ mu_tt + B @ u_t
    P_t1t = A @ P_tt @ A.T + Q
    return mu_t1t, P_t1t


# ---------------- 5. correct: mu_t+1|t+1, P_t+1|t+1 ----------------
def correct(mu_t1t, P_t1t, z_t1, params):
    C, R = measurement_matrices(params["sigma_gps"])

    y = z_t1 - C @ mu_t1t
    S = C @ P_t1t @ C.T + R
    K = P_t1t @ C.T @ np.linalg.inv(S)

    mu_t1t1 = mu_t1t + K @ y
    P_t1t1 = (np.eye(6) - K @ C) @ P_t1t
    P_t1t1 = 0.5 * (P_t1t1 + P_t1t1.T)
    return mu_t1t1, P_t1t1


# ---------------- loop ----------------
def step(belief, sensor_type, data, t, params):
    mu, P = belief["mu"], belief["P"]

    if sensor_type == "IMU":
        dt = t - belief["t_last"]
        if dt <= 0.0:
            return {**belief, "t_last": max(t, belief["t_last"])}
        u_t = imu_to_u(data)
        mu, P = predict(mu, P, u_t, dt, params)
        return {"mu": mu, "P": P, "t_last": t}

    if sensor_type == "GPS":
        z_t1 = gps_to_z(data, params["origin"])
        mu, P = correct(mu, P, z_t1, params)
        return {"mu": mu, "P": P, "t_last": belief["t_last"]}

    return belief   # belief: mu (6x1) = [px,py,pz,vx,vy,vz], P (6x6) covariance, t_last = time of last IMU reading [s]


# ---------------- 6. outputs ----------------
def position_belief(belief):
    mu_p = belief["mu"][0:3, 0].copy()
    P_p = belief["P"][0:3, 0:3].copy()
    return mu_p, P_p


def nees_position(belief, p_true):
    mu_p, P_p = position_belief(belief)
    e = mu_p - np.asarray(p_true, dtype=float)
    return float(e @ np.linalg.inv(P_p) @ e)
