"""Variable mass: mass, CG and pitch inertia as the fuel is burnt ('A/C parameters' of gtm_design.slx)."""

import numpy as np

from sim.gtm.units import LB, SLUG_FT2


def mass_properties(fuel_used, p):
    """Mass [kg], CG [x, z] [m] and Iyy [kg.m^2] after burning fuel_used [kg].

    NASA 'fuel cg shift' function: the aft tank empties first, then the forward tank. NASA writes
    the forward-tank term max(0, used - fwdfuel); with its equal tanks (5.74 lb each) this is the
    same as max(0, used - aftfuel), used here so that unequal tanks (model mismatch) stay correct.
    Iyy: full-fuel value plus NASA's polynomial in the fuel used (lb).
    """
    used = np.clip(fuel_used, 0.0, p.fuel_capacity)
    mass0 = np.asarray(p.mass0, dtype=float)
    mass = mass0 - used

    from_aft = np.minimum(p.fuel_aft, used)
    from_fwd = np.maximum(0.0, used - p.fuel_aft)
    moment = (mass0[..., None] * p.cg0 - np.asarray(from_aft)[..., None] * p.pos_aft
              - np.asarray(from_fwd)[..., None] * p.pos_fwd)
    cg = moment / mass[..., None]

    Iyy = p.Iyy0 + SLUG_FT2 * np.polyval(p.Iyy_fuel_coefs, used / LB)
    return mass, cg, Iyy
