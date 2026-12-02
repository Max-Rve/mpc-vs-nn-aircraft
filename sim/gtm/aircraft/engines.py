"""The two JetCat P70 engines ('Engines' subsystem of gtm_design.slx).

Throttle [%] -> second-order lag (state eta, in dynamics.py) -> reference RPM [%] -> thrust [lbf]
and fuel flow [lb/min], NASA polynomials in params.py.
"""

import numpy as np

from sim.gtm.units import FT, LB, LBF


def engines(eta, qbar, pratio, cg, p):
    """Body-axis force Fx, Fz [N], pitching moment about the CG [N.m], total fuel flow [kg/s] and
    thrust of one engine [N].

    eta: throttle-lag state [%]; qbar: dynamic pressure [Pa]; pratio: p / p0; cg: [x, z] [m].
    """
    throttle_lagged = eta @ p.lag_C
    rpm = np.polyval(p.throttle_coefs, throttle_lagged)          # % of 123 000 rpm
    ram_drag = p.ram_drag_coef * (qbar / (LBF / FT**2)) * (p.S / FT**2)
    thrust = np.maximum(0.0, np.polyval(p.thrust_coefs, rpm) * pratio - ram_drag) * LBF
    fuel_flow = 2.0 * np.polyval(p.fuel_flow_coefs, rpm) * LB / 60.0

    Fx = sum(thrust * np.cos(pitch) * np.cos(yaw) for pitch, yaw in zip(p.engine_pitch, p.engine_yaw))
    Fz = sum(-thrust * np.sin(pitch) * np.cos(yaw) for pitch, yaw in zip(p.engine_pitch, p.engine_yaw))
    arm = p.pos_engine - cg
    My = arm[..., 1] * Fx - arm[..., 0] * Fz
    return Fx, Fz, My, fuel_flow, thrust
