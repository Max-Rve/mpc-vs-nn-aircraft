"""On-board sensors: measured quantities and their noise.

Noise identified on the AirSTAR flight data, NoiseParams_T2.m (std :16-27, bias :50-61):
outputs [true airspeed, alpha, q, theta, altitude]; theta and q from the MIDG inertial unit.
"""

import numpy as np

from sim.gtm.aircraft.dynamics import air_data
from sim.gtm.units import DEG, FT, KNOT

OUTPUT_NAMES = ("airspeed", "alpha", "q", "theta", "h")
NOISE_STD = np.array([0.06 * KNOT, 0.031 * DEG, 0.4737 * DEG, 0.02 * DEG, 2.36 * FT])
NOISE_BIAS = np.array([0.07 * KNOT, 0.0, -0.0115 * DEG, -0.09 * DEG, 0.0])


def outputs(x, wind=None):
    """Noise-free measured quantities [airspeed, alpha, q, theta, h]."""
    x = np.asarray(x, dtype=float)
    V, alpha = air_data(x, np.zeros(4) if wind is None else wind)
    return np.stack([V, alpha, x[..., 4], x[..., 5], x[..., 1]], axis=-1)


def measure(x, rng, wind=None, std=NOISE_STD, bias=NOISE_BIAS):
    """Measured outputs with the NASA sensor noise (white noise plus constant bias)."""
    y = outputs(x, wind)
    return y + bias + rng.normal(0.0, std, size=y.shape)
