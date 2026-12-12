"""Nonlinear (PID) position controller: the outer loop taken out of the Pegasus NonlinearController.

Used by internal_controller.py when sim_config.CONTROLLER["controller"] = "nonlinear_controller".
Output a_des [m/s^2], world frame (ENU), WITHOUT gravity; the internal controller does F_des = m * (a_des + g z).
"""
import numpy as np


class Controller:
    def __init__(self, params, m):
        """params: sim_config.CONTROLLER (Kp, Kd, Ki lists of 3). m: vehicle mass [kg] (gains act on force)."""
        self.Kp = np.diag(params["Kp"])
        self.Kd = np.diag(params["Kd"])
        self.Ki = np.diag(params["Ki"])
        self.m = m
        self.int = np.zeros(3)          # integral of the position error

    def compute_a_des(self, t, p, v, ref, dt):
        """t: time [s], p/v: true position/velocity, ref: callable ref(t) -> (p_ref, v_ref, a_ref), dt: step [s]."""
        p_ref, v_ref, a_ref = ref(t)
        ep = p - p_ref
        ev = v - v_ref
        self.int = self.int + (ep * dt)
        return a_ref - (self.Kp @ ep + self.Kd @ ev + self.Ki @ self.int) / self.m
