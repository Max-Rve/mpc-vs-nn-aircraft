"""NASA GTM T-2 parameters for the longitudinal model, converted to SI.

Source: NASA Langley GTM_DesignSim, https://github.com/nasa/GTM_DesignSim, commit
9717143270144aca1f5d38d7c24c0fce678d1589 (2019-08-22), NASA Open Source Agreement 1.3.
The files used are copied in G0_Simulateur/Références/GTM_sources/ (with the licence):
    AC_baseparams_T2.m            mass, inertia, geometry, fuel tanks, engine positions
    init_design.m                 simulation defaults (ram drag, initial condition, wind shear)
    gtm_design.slx                engine model (mask of GTM_T2/Engines/Left_Engine Jetcat P70),
                                  servos (masks of GTM_T2/Actuators/.../ElevatorLOBServo)
    NoiseParams_T2.m              sensor noise identified on the AirSTAR flight data (sensors.py)
    T2_polynomial_aerodatabase.mat  aerodynamic tables (aero.py)
"file.m:13" below means line 13 of that file.

Copyright 2009 United States Government as represented by the Administrator of the National
Aeronautics and Space Administration. No copyright is claimed in the United States under Title 17,
U.S. Code. All Other Rights Reserved. This package is a Modification of GTM_DesignSim made by the
IPSA PMI project on 2026-10-11: Python port of the longitudinal model (NASA Open Source Agreement).

The aircraft is the 5.5 % dynamically scaled twin-jet transport flown by NASA (AirSTAR).
Body axes: x forward, z down. Positions are in the NASA Aircraft Reference System (origin ahead
of the nose, x forward, z down), only their differences are used.

The fields may be arrays of shape (N,) to simulate N aircraft at once (model mismatch).
"""

from dataclasses import dataclass, field

import numpy as np

from sim.gtm.units import DEG, FT, G_FT, LB, SLUG, SLUG_FT2


def _xz(position_ft):
    """x and z of a NASA position [x, y, z] in ft, in m."""
    return np.array([position_ft[0], position_ft[2]]) * FT


_LE_MAC = 4.5462                    # ft, AC_baseparams_T2.m:46
_CBAR_FT = 0.9153                   # ft, AC_baseparams_T2.m:44


@dataclass(frozen=True)
class GTMParams:
    name: str = "NASA GTM T-2"

    # Mass and inertia at full fuel, gear up, about the full-fuel CG
    mass0: float = 57.75 / G_FT * SLUG          # kg, w0 = 57.75 lb, AC_baseparams_T2.m:13
    Ixx0: float = 1.221 * SLUG_FT2              # kg.m^2, :22 (not measured, NASA comment :17)
    Iyy0: float = 4.655 * SLUG_FT2              # kg.m^2, :23 (NASA inertia file; only Ixx and the
                                                # products are flagged as not measured, :17-18)
    Izz0: float = 5.587 * SLUG_FT2              # kg.m^2, :24
    Ixz0: float = 0.274 * SLUG_FT2              # kg.m^2, :25 (CAD estimate, :18)

    # Geometry, AC_baseparams_T2.m:43-45
    S: float = 5.9018 * FT**2                   # m^2, reference wing area
    cbar: float = _CBAR_FT * FT                 # m, mean aerodynamic chord
    b: float = 6.8488 * FT                      # m, wing span

    # x, z positions [m]: full-fuel CG (21.99 % MAC, :47) and aerodynamic reference point
    # (25 % MAC, :48) about which the moment coefficients are given
    cg0: np.ndarray = field(default_factory=lambda: _xz([-(_LE_MAC + _CBAR_FT * 0.2199), 0, -0.9761]))
    cp: np.ndarray = field(default_factory=lambda: _xz([-(_LE_MAC + _CBAR_FT * 0.25), 0, -0.9401]))

    # Fuel tanks, AC_baseparams_T2.m:51-54. The aft tank empties first (mass.py)
    fuel_fwd: float = 5.74 * LB                 # kg
    fuel_aft: float = 5.74 * LB                 # kg
    pos_fwd: np.ndarray = field(default_factory=lambda: _xz(np.array([-53.43, 0.0, -13.86]) / 12))
    pos_aft: np.ndarray = field(default_factory=lambda: _xz(np.array([-62.30, 0.0, -13.86]) / 12))
    # Iyy change with the fuel used: Iyy0 + polyval(coefs, fuel used in lb) in slug.ft^2 (:39)
    Iyy_fuel_coefs: tuple = (0.000032526556068, -0.000298176766717, 0.002102173236731)

    # Engines (two JetCat P70), AC_baseparams_T2.m:57-60 (positions not part of NASA's 9/8/09
    # measurement campaign, comment :57-58).
    # Both have the same x, z; pitch and yaw offsets of the thrust line [rad]
    pos_engine: np.ndarray = field(default_factory=lambda: _xz(np.array([-51.903, 0.0, -7.71]) / 12))
    engine_pitch: tuple = (1.98 * DEG, 1.95 * DEG)
    engine_yaw: tuple = (2.22 * DEG, -1.18 * DEG)

    # JetCat P70 model, mask of Engines/Left_Engine Jetcat P70 in gtm_design.slx.
    # Throttle [%] -> second-order lag -> reference RPM [%] -> thrust [lbf] and fuel flow [lb/min]
    lag_A: np.ndarray = field(default_factory=lambda: np.array([[-1.336, -0.7314], [1.0, 0.0]]))
    lag_B: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0]))
    lag_C: np.ndarray = field(default_factory=lambda: np.array([-0.1474, 0.7314]))
    throttle_coefs: tuple = (0.000033035538475, -0.008354385314499, 1.191126728328792, 31.518959847101669)
    thrust_coefs: tuple = (0.000014847593013, 0.0, 0.0, 0.412662356277121)
    fuel_flow_coefs: tuple = (0.000046800927870, -0.000779344124807, 0.122178501497750)
    ram_drag_coef: float = 0.010                # init_design.m:102

    # Elevator servo, mask of Actuators/.../ElevatorLOBServo in gtm_design.slx:
    # first-order lag of bandwidth 5 Hz, rate limit 300 deg/s, travel -30 to +20 deg
    servo_bandwidth: float = 2.0 * np.pi * 5.0  # rad/s
    servo_rate: float = 300.0 * DEG             # rad/s
    elevator_min: float = -30.0 * DEG
    elevator_max: float = 20.0 * DEG
    throttle_min: float = 0.0                   # %, saturation 'L Throttle' in Actuators
    throttle_max: float = 100.0

    @property
    def fuel_capacity(self):
        return self.fuel_fwd + self.fuel_aft


GTM = GTMParams()
