"""Linear MPC position controller (cvxpy), used when sim_config.CONTROLLER["controller"] = "mpc".

Output a_des [m/s^2], world frame (ENU), WITHOUT gravity (internal_controller adds g), same as nonlinear_controller.

Model (matrix form), state x = [p; v] (6), input u = a_des (3), step h = MPC["dt"]:
    x[k+1] = A x[k] + B u[k],   A = [[I, hI], [0, I]],   B = [[h^2/2 I], [h I]]
    p = Cp x,  v = Cv x,        Cp = [I 0],  Cv = [0 I]
Reference: ref(t + k h) -> (p_ref, v_ref, a_ref), k = 0..N. Same (t, p, v, a) form as the CSVs and the FPP path
(planning/plan_path.py npz / Bezier curve + derivatives), so an FPP path plugs in through ref(t).
position_box uses the FPP box form L <= p <= U.

Cost J = sum of the penalties switched on in sim_config.MPC["penalties"] (weights are diagonals [x, y, z]):
    stage_position     sum_{k=1}^{N-1} (Cp x_k - p_ref_k)^T Q_p (Cp x_k - p_ref_k)
    stage_velocity     sum_{k=1}^{N-1} (Cv x_k - v_ref_k)^T Q_v (Cv x_k - v_ref_k)
    terminal_position  (Cp x_N - p_ref_N)^T P_p (Cp x_N - p_ref_N)
    terminal_velocity  (Cv x_N - v_ref_N)^T P_v (Cv x_N - v_ref_N)
    input              sum_{k=0}^{N-1} u_k^T R u_k                               (effort)
    input_deviation    sum_{k=0}^{N-1} (u_k - a_ref_k)^T R_ref (u_k - a_ref_k)   (feed-forward)
    input_rate         sum_{k=0}^{N-1} (u_k - u_{k-1})^T R_du (u_k - u_{k-1}),  u_{-1} = last applied a_des
Constraints: dynamics + x_0 = current state (always), plus the ones switched on in sim_config.MPC["constraints"]:
    accel_limit        a_min <= u_k <= a_max   (per axis; z min > -g keeps some thrust so x/y stay controllable)
    velocity_limit     -v_max <= Cv x_k <= v_max                (k = 1..N)
    position_box       L <= Cp x_k <= U                         (k = 1..N)
    accel_rate_limit   -du_max <= u_k - u_{k-1} <= du_max
The problem is built once with cp.Parameters (x0, refs, u_prev); each solve only fills in numbers.
Re-solved every MPC["solve_every"] physics steps; a_des = u_0 is held in between.
If a solve fails (infeasible / solver error), a RuntimeError stops the sim (t, status) - no silent fallback.
"""
import os
import sys

import numpy as np

_PYLIBS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "pylibs")
if os.path.abspath(_PYLIBS) not in sys.path:
    sys.path.insert(0, os.path.abspath(_PYLIBS))
import cvxpy as cp

import sim_config

PENALTIES = ["stage_position", "stage_velocity", "terminal_position", "terminal_velocity",
             "input", "input_deviation", "input_rate"]
CONSTRAINTS = {"accel_limit": ["min", "max"], "velocity_limit": ["max"], "position_box": ["min", "max"],
               "accel_rate_limit": ["max"]}


def check_config(cfg):
    """Every setting must be filled in (no None); unknown or missing keys are errors."""
    missing = [k for k in ("horizon", "dt", "solve_every", "solver") if cfg.get(k) is None]
    for name in PENALTIES:
        e = cfg["penalties"].get(name)
        if e is None or e.get("use") is None:
            missing.append(f"penalties.{name}.use")
        elif e["use"] and e.get("weight") is None:
            missing.append(f"penalties.{name}.weight")
    for name, keys in CONSTRAINTS.items():
        e = cfg["constraints"].get(name)
        if e is None or e.get("use") is None:
            missing.append(f"constraints.{name}.use")
        elif e["use"]:
            missing += [f"constraints.{name}.{k}" for k in keys if e.get(k) is None]
    unknown = [n for n in cfg["penalties"] if n not in PENALTIES] + \
              [n for n in cfg["constraints"] if n not in CONSTRAINTS]
    if missing or unknown:
        raise ValueError(f"sim_config.MPC: not set: {missing}" + (f"; unknown: {unknown}" if unknown else ""))
    if not any(cfg["penalties"][n]["use"] for n in PENALTIES):
        raise ValueError("sim_config.MPC: no penalty switched on (J would be 0)")


class Controller:
    def __init__(self, params, m):
        """params: sim_config.CONTROLLER (not used by the MPC; its settings are sim_config.MPC). m: mass (not used)."""
        cfg = sim_config.MPC
        check_config(cfg)
        self.N = N = int(cfg["horizon"])
        self.h = h = float(cfg["dt"])
        self.solve_every = int(cfg["solve_every"])
        self.solver = cfg["solver"]

        # ---- model matrices ----
        I3, Z3 = np.eye(3), np.zeros((3, 3))
        self.A = np.block([[I3, h * I3], [Z3, I3]])
        self.B = np.vstack([0.5 * h**2 * I3, h * I3])
        self.Cp = np.hstack([I3, Z3])
        self.Cv = np.hstack([Z3, I3])
        A, B, Cp, Cv = self.A, self.B, self.Cp, self.Cv

        # ---- variables and parameters ----
        x = cp.Variable((6, N + 1))
        u = cp.Variable((3, N))
        self.x0 = cp.Parameter(6)
        self.p_ref = cp.Parameter((3, N + 1))
        self.v_ref = cp.Parameter((3, N + 1))
        self.a_ref = cp.Parameter((3, N))
        self.u_prev = cp.Parameter(3)
        p_ref, v_ref, a_ref, u_prev = self.p_ref, self.v_ref, self.a_ref, self.u_prev
        self.u = u

        # u_{k-1} for k = 0..N-1  (u_{-1} = last applied a_des)
        def du(k):
            return u[:, k] - (u_prev if k == 0 else u[:, k - 1])

        P = cfg["penalties"]
        W = {n: np.diag(P[n]["weight"]) for n in PENALTIES if P[n]["use"]}

        # ---- penalties ----
        terms = {}
        if "stage_position" in W:
            terms["stage_position"] = sum(cp.quad_form(Cp @ x[:, k] - p_ref[:, k], W["stage_position"]) for k in range(1, N))
        if "stage_velocity" in W:
            terms["stage_velocity"] = sum(cp.quad_form(Cv @ x[:, k] - v_ref[:, k], W["stage_velocity"]) for k in range(1, N))
        if "terminal_position" in W:
            terms["terminal_position"] = cp.quad_form(Cp @ x[:, N] - p_ref[:, N], W["terminal_position"])
        if "terminal_velocity" in W:
            terms["terminal_velocity"] = cp.quad_form(Cv @ x[:, N] - v_ref[:, N], W["terminal_velocity"])
        if "input" in W:
            terms["input"] = sum(cp.quad_form(u[:, k], W["input"]) for k in range(N))
        if "input_deviation" in W:
            terms["input_deviation"] = sum(cp.quad_form(u[:, k] - a_ref[:, k], W["input_deviation"]) for k in range(N))
        if "input_rate" in W:
            terms["input_rate"] = sum(cp.quad_form(du(k), W["input_rate"]) for k in range(N))
        J = sum(terms.values())
        self.terms = terms

        # ---- constraints ----
        C = cfg["constraints"]
        constraints = [x[:, 0] == self.x0]
        constraints += [x[:, k + 1] == A @ x[:, k] + B @ u[:, k] for k in range(N)]
        if C["accel_limit"]["use"]:
            a_min = np.array(C["accel_limit"]["min"], dtype=float)
            a_max = np.array(C["accel_limit"]["max"], dtype=float)
            constraints += [u >= a_min[:, None], u <= a_max[:, None]]
        if C["velocity_limit"]["use"]:
            v_max = np.array(C["velocity_limit"]["max"], dtype=float)
            constraints += [Cv @ x[:, 1:] <= v_max[:, None], Cv @ x[:, 1:] >= -v_max[:, None]]
        if C["position_box"]["use"]:
            L = np.array(C["position_box"]["min"], dtype=float)
            U = np.array(C["position_box"]["max"], dtype=float)
            constraints += [Cp @ x[:, 1:] >= L[:, None], Cp @ x[:, 1:] <= U[:, None]]
        if C["accel_rate_limit"]["use"]:
            du_max = np.array(C["accel_rate_limit"]["max"], dtype=float)
            constraints += [cp.abs(du(k)) <= du_max for k in range(N)]

        self.problem = cp.Problem(cp.Minimize(J), constraints)
        assert self.problem.is_dpp()

        self.a_des = np.zeros(3)      # held between solves; also u_{-1}
        self.steps = 0                # physics steps since the last solve
        self.solved_once = False
        self.last_solve_time = None   # [s] solver wall time of the last solve

    def compute_a_des(self, t, p, v, ref, dt):
        """t: time [s], p/v: true position/velocity, ref: callable ref(t) -> (p_ref, v_ref, a_ref), dt: physics step."""
        if self.solved_once and self.steps < self.solve_every:
            self.steps += 1
            return self.a_des
        self.steps = 1

        refs = [ref(t + k * self.h) for k in range(self.N + 1)]
        self.x0.value = np.concatenate([p, v])
        self.p_ref.value = np.column_stack([r[0] for r in refs])
        self.v_ref.value = np.column_stack([r[1] for r in refs])
        self.a_ref.value = np.column_stack([r[2] for r in refs[:-1]])
        self.u_prev.value = self.a_des

        try:
            self.problem.solve(solver=self.solver, warm_start=True)
        except cp.SolverError as e:
            raise RuntimeError(f"[MPC] t = {t:.3f} s: solver error: {e} | p = {p}, v = {v}") from e
        if self.problem.status not in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE):
            raise RuntimeError(f"[MPC] t = {t:.3f} s: solve failed, status {self.problem.status} | p = {p}, v = {v}")
        self.a_des = np.array(self.u.value[:, 0])
        self.last_solve_time = self.problem.solver_stats.solve_time
        self.solved_once = True
        return self.a_des
