"""Equations of motion of the GTM T-2 (longitudinal, variable mass), trim and linearization.

Port of the longitudinal part of NASA's gtm_design.slx (sources in params.py).

State (SI):
    x = [x, h, u, w, q, theta, delta_e, eta1, eta2, fuel_used]
    x, h            horizontal distance and altitude [m]
    u, w            ground-relative velocity in body axes [m/s]
    q, theta        pitch rate [rad/s] and pitch angle [rad]
    delta_e         elevator position [rad] (elevator servo state)
    eta1, eta2      internal states of the second-order throttle lag, common to both engines (same
                    command): eta1 [%.s], eta2 [%.s^2]; lagged throttle = lag_C @ eta [%]
    fuel_used       fuel burnt since take-off [kg]
Controls:
    u = [delta_e_cmd, throttle_cmd]: elevator command [rad], throttle command [%] (0 to 100)
    delta_e > 0 is trailing edge down (nose-down pitching moment).
Wind: [w_x, w_d, u_g, w_g], see environment/wind.py.

Kept from the NASA simulation: moments transferred from the 25 % MAC reference point to the
actual CG, servo and engine dynamics, 1976 standard atmosphere, fuel burn moving the CG.
The four elevator segments move together. Neglected because they only act laterally: the side
force of the engine yaw offsets (2.22 and -1.18 deg; their cosine is kept in the thrust), the
product of inertia Ixy and the engines' angular momentum. Not modelled: the transport delays of
the NASA model on the commands (5 ms uplink on all commands, 10 ms more on the surface positions
after the servos: GTM_T2/TransportDelay and Actuators/TimeDelay in gtm_design.slx); they would
make the state non-Markovian and are shorter than the 50 ms control step. The NASA model
integrates latitude and longitude on a spherical earth; a flat earth is used here.

All functions accept batched arrays (last axis = components) and params fields of shape (N,).
"""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import root
from scipy.signal import cont2discrete

from sim.gtm.aircraft.aero import aero_coefficients
from sim.gtm.aircraft.engines import engines
from sim.gtm.aircraft.mass import mass_properties
from sim.gtm.aircraft.params import GTM
from sim.gtm.environment.atmosphere import RHO0, atmosphere
from sim.gtm.environment.wind import wind_shear_factor
from sim.gtm.units import DEG, FT, G, KNOT

STATE_NAMES = ("x", "h", "u", "w", "q", "theta", "delta_e", "eta1", "eta2", "fuel_used")
STATE_UNITS = ("m", "m", "m/s", "m/s", "rad/s", "rad", "rad", "%.s", "%.s^2", "kg")
CONTROL_NAMES = ("delta_e_cmd", "throttle_cmd")
CONTROL_UNITS = ("rad", "%")


def air_data(state, wind):
    """True airspeed [m/s] and angle of attack [rad]."""
    state, wind = np.asarray(state, dtype=float), np.asarray(wind, dtype=float)
    theta = state[..., 5]
    cth, sth = np.cos(theta), np.sin(theta)
    shear = wind_shear_factor(state[..., 1])
    w_x, w_d = shear * wind[..., 0], shear * wind[..., 1]
    u_r = state[..., 2] - (w_x * cth - w_d * sth) - wind[..., 2]
    w_r = state[..., 3] - (w_x * sth + w_d * cth) - wind[..., 3]
    return np.sqrt(u_r**2 + w_r**2), np.arctan2(w_r, u_r)


def derivatives(state, controls, wind, p=GTM, fuel_burn=True):
    """Time derivative of the state."""
    state = np.asarray(state, dtype=float)
    controls = np.asarray(controls, dtype=float)
    h, u, w, q, theta, delta_e = (state[..., k] for k in range(1, 7))
    eta, fuel_used = state[..., 7:9], state[..., 9]

    rho, pratio, _ = atmosphere(h)
    V, alpha = air_data(state, wind)
    qbar = 0.5 * rho * V**2
    qhat = q * p.cbar / (2.0 * np.maximum(V, KNOT))           # NASA: airspeed saturated at 1 kt

    mass, cg, Iyy = mass_properties(fuel_used, p)

    C = aero_coefficients(alpha, qhat, delta_e)
    Fx_a = qbar * p.S * C[..., 0]
    Fz_a = qbar * p.S * C[..., 1]
    arm = p.cp - cg                                             # moment transfer to the CG
    My_a = qbar * p.S * p.cbar * C[..., 2] + arm[..., 1] * Fx_a - arm[..., 0] * Fz_a

    Fx_t, Fz_t, My_t, fuel_flow, _ = engines(eta, qbar, pratio, cg, p)

    cth, sth = np.cos(theta), np.sin(theta)
    u_dot = (Fx_a + Fx_t) / mass - G * sth - q * w
    w_dot = (Fz_a + Fz_t) / mass + G * cth + q * u
    q_dot = (My_a + My_t) / Iyy

    # Elevator servo: first-order lag with rate limit, position held at the travel limits
    rate = np.clip(p.servo_bandwidth * (controls[..., 0] - delta_e), -p.servo_rate, p.servo_rate)
    at_stop = ((delta_e >= p.elevator_max) & (rate > 0)) | ((delta_e <= p.elevator_min) & (rate < 0))
    delta_e_dot = np.where(at_stop, 0.0, rate)

    throttle = np.clip(controls[..., 1], p.throttle_min, p.throttle_max)
    eta_dot = eta @ p.lag_A.T + throttle[..., None] * p.lag_B

    burning = fuel_burn & (fuel_used < p.fuel_capacity)
    fuel_dot = np.where(burning, fuel_flow, 0.0)

    return np.concatenate([
        np.stack([u * cth + w * sth, u * sth - w * cth, u_dot, w_dot, q_dot, q, delta_e_dot], axis=-1),
        eta_dot,
        fuel_dot[..., None],
    ], axis=-1)


# ============================================================
# TRIM
# ============================================================

@dataclass(frozen=True)
class Trim:
    airspeed: float          # true airspeed [m/s]
    eas_kt: float            # equivalent airspeed [kt]
    gamma: float             # flight-path angle [rad]
    alpha: float             # rad
    altitude: float          # m
    fuel_used: float         # kg
    state: np.ndarray        # x*
    controls: np.ndarray     # u*
    state_dot: np.ndarray    # f(x*, u*): only x, h (and fuel_used when burning) change


def _trim_state(V, alpha, gamma, delta_e, throttle, altitude, fuel_used, p):
    return np.array([0.0, altitude, V * np.cos(alpha), V * np.sin(alpha), 0.0, alpha + gamma,
                     delta_e, 0.0, throttle / p.lag_C[1], fuel_used])


def solve_trim(p=GTM, airspeed=None, eas_kt=None, alpha=None, gamma=0.0, altitude=800 * FT, fuel_used=0.0):
    """Steady straight flight in calm air (NASA trimgtm with the elevator as pitch surface).

    Give one of: airspeed (true, m/s), eas_kt (equivalent airspeed, kt) or alpha (rad).
    Unknowns: alpha (or airspeed), elevator and throttle. Default altitude: 800 ft, the initial
    condition of NASA's init_design.m.
    """
    if sum(v is not None for v in (airspeed, eas_kt, alpha)) != 1:
        raise ValueError("Give exactly one of airspeed, eas_kt and alpha")

    rho = atmosphere(altitude)[0]
    if eas_kt is not None:
        airspeed = eas_kt * KNOT / np.sqrt(rho / RHO0)

    def unpack(z):
        if alpha is None:
            return airspeed, z[0], z[1], z[2]
        return z[0], alpha, z[1], z[2]

    def residual(z):
        V, a, delta_e, throttle = unpack(z)
        x = _trim_state(V, a, gamma, delta_e, throttle, altitude, fuel_used, p)
        return derivatives(x, [delta_e, throttle], np.zeros(4), p, fuel_burn=False)[2:5]

    guess = [3.0 * DEG if alpha is None else 40.0, 0.0, 40.0]
    solution = root(residual, guess, tol=1e-12)
    if np.max(np.abs(residual(solution.x))) > 1e-8:
        raise RuntimeError("Trim calculation failed")

    V, a, delta_e, throttle = unpack(solution.x)
    if not (p.elevator_min <= delta_e <= p.elevator_max and p.throttle_min <= throttle <= p.throttle_max):
        raise ValueError("Trim outside the elevator or throttle range")

    x = _trim_state(V, a, gamma, delta_e, throttle, altitude, fuel_used, p)
    u = np.array([delta_e, throttle])
    return Trim(float(V), float(V * np.sqrt(rho / RHO0) / KNOT), float(gamma), float(a), float(altitude),
                float(fuel_used), x, u, derivatives(x, u, np.zeros(4), p))


# ============================================================
# LINEARIZATION
# ============================================================

LINEAR_STATES = (0, 1, 2, 3, 4, 5, 6, 7, 8)       # all but fuel_used, which is frozen


@dataclass(frozen=True)
class LinearModel:
    """Affine model around the trim point, fuel frozen, states STATE_NAMES[:9].

        x_bar' = A x_bar + B u_bar + E wind + f0,   x_bar = x - x*, u_bar = u - u*
    f0 = f(x*, u*) is zero except dx/dt (and dh/dt in a climb). Zero-order hold:
        x_bar[k+1] = Ad x_bar[k] + Bd u_bar[k] + Ed wind[k] + cd
    """
    A: np.ndarray
    B: np.ndarray
    E: np.ndarray
    f0: np.ndarray
    Ad: np.ndarray
    Bd: np.ndarray
    Ed: np.ndarray
    cd: np.ndarray
    dt: float
    trim: Trim


def _jacobian(fun, x0, steps):
    columns = []
    for i, h in enumerate(steps):
        dx = np.zeros(len(x0))
        dx[i] = h
        columns.append((fun(x0 + dx) - fun(x0 - dx)) / (2.0 * h))
    return np.column_stack(columns)


def linearize(p, trim, dt=0.05):
    """Central-difference Jacobians at the trim point and their zero-order-hold discretization.

    The NASA tables are piecewise linear in alpha (breakpoints every 1 to 2 deg from 0 to 30 deg):
    at a trim alpha that falls on a breakpoint, the slope is discontinuous and the central
    difference returns the mean of the two one-sided slopes.
    """
    idx = list(LINEAR_STATES)
    x0, u0, w0 = trim.state, trim.controls, np.zeros(4)

    def f_state(xs):
        x = x0.copy()
        x[idx] = xs
        return derivatives(x, u0, w0, p, fuel_burn=False)[idx]

    state_steps = [1.0, 1.0, 1e-4, 1e-4, 1e-6, 1e-6, 1e-6, 1e-4, 1e-4]
    A = _jacobian(f_state, x0[idx], state_steps)
    B = _jacobian(lambda u: derivatives(x0, u, w0, p, fuel_burn=False)[idx], u0, [1e-6, 1e-4])
    E = _jacobian(lambda w: derivatives(x0, u0, w, p, fuel_burn=False)[idx], w0, [1e-4] * 4)
    f0 = derivatives(x0, u0, w0, p, fuel_burn=False)[idx]

    n, n_u = len(idx), 2
    inputs = np.hstack([B, E, f0[:, None]])
    Ad, BEc, _, _, _ = cont2discrete((A, inputs, np.eye(n), np.zeros((n, inputs.shape[1]))), dt, method="zoh")
    return LinearModel(A, B, E, f0, Ad, BEc[:, :n_u], BEc[:, n_u:n_u + 4], BEc[:, -1], float(dt), trim)


def rigid_body_modes(model):
    """Short-period and phugoid of the 4-state model (u, w, q, theta): frequency [Hz], damping.

    Decoupled longitudinal model, as in Example 3 of example_plots.pdf.
    """
    eig = np.linalg.eigvals(model.A[2:6, 2:6])
    pairs = sorted((e for e in eig if e.imag > 0), key=abs)
    if len(pairs) == 1:
        # One oscillatory mode: the other pair is real; the slower mode is the phugoid
        names = ("short_period",) if abs(pairs[0]) > np.max(np.abs(eig[eig.imag == 0])) else ("phugoid",)
    else:
        names = ("phugoid", "short_period")
    return {name: (abs(e) / (2.0 * np.pi), -e.real / abs(e)) for name, e in zip(names, pairs)}
