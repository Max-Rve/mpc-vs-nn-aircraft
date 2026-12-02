"""Wind: ground wind-shear profile and wind histories for the simulation.

A wind history is an array of shape (n_steps, 4) = [w_x, w_d, u_g, w_g]: steady wind along x and
downwards [m/s], gusts in body axes [m/s]. Histories add up, for example
steady_wind(...) + dryden_turbulence(...).

As in NASA's model, the steady wind is its value 1000 ft above the runway; it is reduced closer
to the ground by wind_shear_factor. NASA's turbulence settings (init_turbulence.m: gains for a
Dryden model from NASA TM-4511) are in the release, but no block of the released gtm_design.slx
uses them; turbulence only enters through the wind input. dryden_turbulence therefore uses the
MIL-F-8785C low-altitude Dryden model.
"""

import numpy as np
from scipy.linalg import expm, solve_discrete_lyapunov
from scipy.signal import lfilter, ss2tf, tf2ss

from sim.gtm.units import FT, KNOT

WIND_NAMES = ("w_x", "w_d", "u_g", "w_g")

# NASA settings, init_design.m: wind shear on (:41), runway altitude 12 ft (:58)
WIND_SHEAR = True
RUNWAY_ALT = 12.0 * FT              # m

# MIL-F-8785C: wind speed 20 ft above ground for each turbulence level
TURBULENCE_W20 = {"light": 15 * KNOT, "moderate": 30 * KNOT, "severe": 45 * KNOT}


def wind_shear_factor(h):
    """NASA 'WindShear' block: ln(z / 0.15) / ln(20 / 0.15) / 1.8, z = height above the runway in
    ft limited to 1-1000 ft; about 1 at 1000 ft. Returns 1 when WIND_SHEAR is False."""
    z = np.clip((np.asarray(h, dtype=float) - RUNWAY_ALT) / FT, 1.0, 1000.0)
    factor = np.log(z / 0.15) / np.log(20.0 / 0.15) / 1.8
    return factor if WIND_SHEAR else np.ones_like(factor)


def steady_wind(n_steps, along_x, down=0.0):
    """Constant wind [m/s] along x (tailwind > 0 when flying towards +x) and downwards."""
    wind = np.zeros((n_steps, 4))
    wind[:, 0], wind[:, 1] = along_x, down
    return wind


def one_minus_cosine_gust(n_steps, dt, start, duration, amplitude):
    """Discrete '1 - cosine' gust in body axes; amplitude = peak [u_g, w_g] in m/s."""
    t = np.arange(n_steps) * dt
    active = (t >= start) & (t <= start + duration)
    shape = np.where(active, 0.5 * (1.0 - np.cos(2.0 * np.pi * (t - start) / duration)), 0.0)

    wind = np.zeros((n_steps, 4))
    wind[:, 2:] = shape[:, None] * np.asarray(amplitude, dtype=float)
    return wind


def dryden_turbulence(n_steps, dt, rng, airspeed=39.0, altitude=800 * FT, intensity="light"):
    """Dryden turbulence in body axes [u_g, w_g], MIL-F-8785C low-altitude model (below 1000 ft).

    H_u = 1 / (1 + T_u s), H_w = (1 + sqrt(3) T_w s) / (1 + T_w s)^2, T = L / airspeed, each
    scaled to its standard deviation; frozen turbulence at the given airspeed (default 39 m/s,
    the 75 kt trim). intensity: "light", "moderate", "severe", or W20 in m/s.
    """
    if altitude > 1000 * FT:
        raise ValueError("Low-altitude Dryden model is only valid below 1000 ft")

    h = max(altitude / FT, 10.0)
    W20 = TURBULENCE_W20[intensity] if isinstance(intensity, str) else float(intensity)

    sigma_w = 0.1 * W20
    sigma_u = sigma_w / (0.177 + 0.000823 * h) ** 0.4
    T_u = h / (0.177 + 0.000823 * h) ** 1.2 * FT / airspeed
    T_w = h * FT / airspeed

    channels = [
        ([1.0], [T_u, 1.0], sigma_u),
        ([np.sqrt(3.0) * T_w, 1.0], [T_w**2, 2.0 * T_w, 1.0], sigma_w),
    ]

    # Burn-in so that the returned samples start in the stationary regime
    n_burn = int(10.0 * max(T_u, T_w) / dt) + 1
    wind = np.zeros((n_steps, 4))

    for j, (num, den, sigma) in enumerate(channels):
        Phi, G, C = _shaping_filter(num, den, sigma, dt)
        noise = rng.standard_normal((n_burn + n_steps, G.shape[1]))
        y = np.zeros(n_burn + n_steps)
        for i in range(G.shape[1]):
            b, a = ss2tf(Phi, G[:, [i]], C, np.zeros((1, 1)))
            y += lfilter(b[0], a, noise[:, i])
        wind[:, 2 + j] = y[n_burn:]

    return wind


def _shaping_filter(num, den, sigma, dt):
    """Exact discretization of a filter driven by unit-intensity white noise (Van Loan).

    Returns Phi, G, C with x[k+1] = Phi x[k] + G n[k], n ~ N(0, I), y = C x and std(y) = sigma.
    """
    A, B, C, _ = tf2ss(num, den)
    n = A.shape[0]

    F = expm(np.block([[-A, B @ B.T], [np.zeros((n, n)), A.T]]) * dt)
    Phi = F[n:, n:].T
    Q = Phi @ F[:n, n:]
    Q = 0.5 * (Q + Q.T)

    P = solve_discrete_lyapunov(Phi, Q)
    gain = sigma / np.sqrt((C @ P @ C.T).item())
    return Phi, np.linalg.cholesky(Q), gain * C
