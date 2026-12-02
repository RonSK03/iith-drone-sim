"""CircleController: makes a drone fly an endless horizontal circle.

Must be imported only AFTER SimulationApp has started, because NonlinearController
imports carb and pegasus, which only exist once Isaac Sim is running.
"""
import sys
from pathlib import Path

import numpy as np

# NonlinearController is not part of the installed pegasus package; it lives in
# PegasusSimulator/examples/utils. Add that folder to the import path (relative to this
# file, so it works both on the host and inside the container). Pegasus is not modified.
_PEGASUS_UTILS = Path(__file__).resolve().parents[2] / "PegasusSimulator" / "examples" / "utils"
sys.path.insert(0, str(_PEGASUS_UTILS))
from nonlinear_controller import NonlinearController  # noqa: E402


class CircleController(NonlinearController):
    """Tracks a circle of the given radius, at the given altitude, at angular speed omega.

    The reference is a pure cos/sin of time with no end time, so the drone circles
    until the app is closed. One lap takes 2*pi/omega seconds.
    No trajectory CSV is used, so the parent's CSV index/end logic never applies.
    """

    def __init__(self, radius, altitude, omega, results_file=None):
        # Store circle settings. Named radius/altitude/omega on purpose: the parent
        # already uses self.R, self.p, self.v, self.w, self.a for the vehicle state.
        self.radius = radius
        self.altitude = altitude
        self.omega = omega

        # Set up the parent controller with no CSV and the same gains as 4_circle.py
        super().__init__(
            trajectory_file=None,
            results_file=results_file,
            Ki=[0.5, 0.5, 0.5],
            Kr=[2.0, 2.0, 2.0],
        )

    def reset_statistics(self):
        # Pegasus calls this when the timeline starts playing. The parent sets
        # total_time = -5.0 when there is no CSV; reset to 0 so at t=0 the target is
        # (radius, 0, altitude), directly above a drone spawned at (radius, 0).
        super().reset_statistics()
        self.total_time = 0.0

    # Desired position and its time derivatives (velocity, acceleration, jerk) at time t.
    # t grows without limit, so the circle repeats forever.
    def pd(self, t, s, reverse=False):
        r, w = self.radius, self.omega
        return np.array([r * np.cos(w * t), r * np.sin(w * t), self.altitude])

    def d_pd(self, t, s, reverse=False):
        r, w = self.radius, self.omega
        return np.array([-r * w * np.sin(w * t), r * w * np.cos(w * t), 0.0])

    def dd_pd(self, t, s, reverse=False):
        r, w = self.radius, self.omega
        return np.array([-r * w**2 * np.cos(w * t), -r * w**2 * np.sin(w * t), 0.0])

    def ddd_pd(self, t, s, reverse=False):
        r, w = self.radius, self.omega
        return np.array([r * w**3 * np.sin(w * t), -r * w**3 * np.cos(w * t), 0.0])
