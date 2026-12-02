"""1976 standard atmosphere, first layer: port of NASA's layer1atm (gtm_design.slx)."""

import numpy as np

from sim.gtm.units import FT, SLUG

RHO0 = 0.0023769 * SLUG / FT**3     # kg/m^3, sea-level density of the NASA atmosphere


def atmosphere(h):
    """Density [kg/m^3], pressure ratio p / p0 and speed of sound [m/s] at altitude h [m].

    US units inside, as in NASA's function; geometric altitude limited to 0 to 11 km geopotential.
    """
    r, gamma, g = 1716.55915670803, 1.4, 32.17405
    t_sl, p_sl = 288.15 * 1.8, 2116.22
    re = 20855531.5
    km = 1000.0 / 0.3048

    z = np.asarray(h, dtype=float) / FT
    h_gp = np.clip(re * z / (re + z), 0.0, 11.0 * km)
    lapse = -6.5 * 1.8 / km
    t = t_sl + lapse * h_gp
    p = p_sl * (t / t_sl) ** (-g / r / lapse)
    rho = p / (r * t)
    return rho * SLUG / FT**3, p / p_sl, np.sqrt(gamma * r * t) * FT
