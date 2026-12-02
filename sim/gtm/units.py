"""Unit conversions from the US units of the NASA data to SI.

NASA computes the mass as weight / 32.17405 ('A/C parameters' subsystem of gtm_design.slx).
"""

import numpy as np

FT = 0.3048                         # m
LBF = 4.4482216152605               # N
G_FT = 32.17405                     # ft/s^2
G = G_FT * FT                       # m/s^2
SLUG = LBF / FT                     # kg
LB = SLUG / G_FT                    # kg, mass of one pound of weight
SLUG_FT2 = SLUG * FT**2             # kg.m^2
KNOT = 1852.0 / 3600.0              # m/s
DEG = np.pi / 180.0                 # rad
