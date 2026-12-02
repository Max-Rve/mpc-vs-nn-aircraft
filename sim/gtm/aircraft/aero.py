"""Longitudinal aerodynamics of the GTM T-2 from NASA's wind-tunnel tables.

Tables: sim/gtm/data/T2_polynomial_aerodatabase.mat (NASA polynomial
fit of the wind-tunnel data of the 5.5 % model). Build-up: 'Aero' subsystem of gtm_design.slx,
reduced to the longitudinal case (sideslip 0; stabilizer, flaps, spoilers, ailerons and rudder at
0; gear up; no damage: all their table increments are then exactly zero).
"""

from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.io import loadmat

TABLE_FILE = Path(__file__).resolve().parents[1] / "data" / "T2_polynomial_aerodatabase.mat"


@dataclass(frozen=True)
class AeroTables:
    """Longitudinal slices (sideslip 0, stabilizer 0) of the NASA tables, outputs [CX, CZ, Cm].

    base:    C6_bas(alpha, beta = 0)                          alpha in deg
    elev:    dC3_ele(alpha, beta = 0, stab = 0, elevator)     elevator in deg, one segment
    damping: dC3_q(alpha, qhat), qhat = q cbar / (2 V)        forced-oscillation data
    """
    alpha_base: np.ndarray
    base: np.ndarray
    alpha_elev: np.ndarray
    elevator: np.ndarray
    elev: np.ndarray
    alpha_damping: np.ndarray
    qhat: np.ndarray
    damping: np.ndarray


@lru_cache(maxsize=1)
def aero_tables():
    if not TABLE_FILE.is_file():
        raise FileNotFoundError(f"NASA aerodynamic tables not found: {TABLE_FILE}. It must stay in "
                                "sim/gtm/data/.")
    d = loadmat(TABLE_FILE, squeeze_me=True, struct_as_record=False)

    bas, ele, dq = d["C6_bas"], d["dC3_ele"], d["dC3_q"]
    j_bas = int(np.flatnonzero(bas.beta == 0)[0])
    j_ele = int(np.flatnonzero(ele.beta == 0)[0])
    k_stab = int(np.flatnonzero(ele.stab == 0)[0])

    return AeroTables(
        alpha_base=bas.alpha.astype(float),
        base=bas.data[:, j_bas, :][:, [0, 2, 4]],
        alpha_elev=ele.alpha.astype(float),
        elevator=ele.elev.astype(float),
        elev=ele.data[:, j_ele, k_stab, :, :],
        alpha_damping=dq.alpha.astype(float),
        qhat=dq.qhat.astype(float),
        damping=dq.data,
    )


def _bracket(grid, x):
    """Interval index and fraction; the fraction leaves [0, 1] for linear extrapolation."""
    i = np.clip(np.searchsorted(grid, x, side="right") - 1, 0, len(grid) - 2)
    return i, (x - grid[i]) / (grid[i + 1] - grid[i])


def _interp1(grid, table, x):
    i, f = _bracket(grid, x)
    f = f[..., None]
    return table[i] * (1.0 - f) + table[i + 1] * f


def _interp2(grid1, grid2, table, x1, x2):
    """Bilinear interpolation with linear extrapolation, like Simulink's Interpolation Using Prelookup."""
    i, f = _bracket(grid1, x1)
    j, g = _bracket(grid2, x2)
    f, g = f[..., None], g[..., None]
    return (table[i, j] * (1.0 - f) * (1.0 - g) + table[i + 1, j] * f * (1.0 - g)
            + table[i, j + 1] * (1.0 - f) * g + table[i + 1, j + 1] * f * g)


def aero_coefficients(alpha, qhat, delta_e):
    """[CX, CZ, Cm] in body axes, Cm about the 25 % MAC reference point (alpha, delta_e in rad).

    Sum of the NASA build-up: basic airframe, elevator increment of the four segments (each
    0.25 * [table(delta_e) - table(0)]), forced-oscillation pitch damping. The rotary-balance term
    is 0 in pure pitching motion (Hybrid Kalviste blending gives omega = 0 when p = r = 0).
    All tables are extrapolated linearly outside their range, as in NASA's lookups of the
    undamaged aircraft (DamageCase 0: 'Rotary Blended UnDamaged Case' for the damping table;
    only the damaged-aircraft path clips it).
    """
    t = aero_tables()
    a = np.rad2deg(alpha)
    de = np.rad2deg(delta_e)
    return (_interp1(t.alpha_base, t.base, a)
            + _interp2(t.alpha_elev, t.elevator, t.elev, a, de)
            - _interp2(t.alpha_elev, t.elevator, t.elev, a, np.zeros_like(de))
            + _interp2(t.alpha_damping, t.qhat, t.damping, a, qhat))
