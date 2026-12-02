"""Time simulation of the aircraft in its environment: discrete-time plants at the control rate.

    x     = [x, h, u, w, q, theta, delta_e, eta1, eta2, fuel_used]   (aircraft/dynamics.py)
    u     = [delta_e_cmd, throttle_cmd]                              rad, %
    wind  = [w_x, w_d, u_g, w_g], held constant over the step (None = calm air)

The actuator limits are part of the dynamics (servo rate and travel, throttle saturation), so
step() and predict() integrate the same equations; step() also stores the state.

Batched simulation: reset() with x0 of shape (N, 10) simulates N aircraft at once; the fields of
params may then be arrays of shape (N,), and a trim must be given (solve_trim needs scalar params).

Model mismatch: build the plant with perturbed params and the nominal trim.
"""

import numpy as np

from sim.gtm.aircraft.dynamics import LINEAR_STATES, air_data, derivatives, linearize, solve_trim
from sim.gtm.aircraft.params import GTM


class _Plant:

    def __init__(self, params, trim, dt):
        self.params = params
        self.trim = solve_trim(params, eas_kt=75.0) if trim is None else trim
        self.dt = float(dt)
        self.n_x, self.n_u = 10, 2
        self.reset()

    def reset(self, x0=None):
        """x0 of shape (10,) or (N, 10); None = trim state."""
        x0 = self.trim.state if x0 is None else np.asarray(x0, dtype=float)
        if x0.ndim not in (1, 2) or x0.shape[-1] != 10 or not np.all(np.isfinite(x0)):
            raise ValueError("x0 must have shape (10,) or (N, 10) with finite values")
        self.x = x0.copy()
        return self.x.copy()

    def step(self, u, wind=None):
        self.x = self.predict(self.x, u, wind)
        return self.x.copy()

    def air_data(self, x=None, wind=None):
        """True airspeed [m/s] and angle of attack [rad]."""
        return air_data(self.x if x is None else x, np.zeros(4) if wind is None else wind)


class NonlinearPlant(_Plant):
    """Full nonlinear model integrated with RK4 (substeps per dt, controls and wind held).

    Default: 20 Hz control, 10 substeps of 5 ms (NASA simulation step: 1/200 s, init_design.m:44).
    fuel_burn=False keeps the mass constant.
    """

    def __init__(self, params=GTM, trim=None, dt=0.05, substeps=10, fuel_burn=True):
        self.substeps = int(substeps)
        self.fuel_burn = bool(fuel_burn)
        super().__init__(params, trim, dt)

    def predict(self, x, u, wind=None):
        x = np.asarray(x, dtype=float)
        u = np.asarray(u, dtype=float)
        wind = np.zeros(4) if wind is None else np.asarray(wind, dtype=float)
        p = self.params

        def f(state):
            return derivatives(state, u, wind, p, self.fuel_burn)

        h = self.dt / self.substeps
        for _ in range(self.substeps):
            k1 = f(x)
            k2 = f(x + 0.5 * h * k1)
            k3 = f(x + 0.5 * h * k2)
            k4 = f(x + h * k3)
            x = x + h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
            x[..., 6] = np.clip(x[..., 6], p.elevator_min, p.elevator_max)
            x[..., 9] = np.minimum(x[..., 9], p.fuel_capacity)
        return x


class LinearPlant(_Plant):
    """Affine model around the trim point (see aircraft/dynamics.LinearModel), fuel frozen."""

    def __init__(self, params=GTM, trim=None, dt=0.05):
        trim = solve_trim(params, eas_kt=75.0) if trim is None else trim
        self.model = linearize(params, trim, dt)
        super().__init__(params, trim, dt)

    def predict(self, x, u, wind=None):
        m, trim = self.model, self.trim
        idx = list(LINEAR_STATES)
        x = np.asarray(x, dtype=float)

        x_bar = x[..., idx] - trim.state[idx]
        x_bar_next = x_bar @ m.Ad.T + (np.asarray(u, dtype=float) - trim.controls) @ m.Bd.T + m.cd
        if wind is not None:
            x_bar_next = x_bar_next + np.asarray(wind, dtype=float) @ m.Ed.T

        x_next = x.copy()
        x_next[..., idx] = trim.state[idx] + x_bar_next
        return x_next
