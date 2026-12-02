"""Scénarios : l'avion vole en palier au trim et une perturbation l'écarte de sa trajectoire.

    calm            air calme, l'avion part un peu à côté du trim (10 m plus haut, 2 m/s plus vite)
    gust            rafale verticale « 1 - cos » de 4 m/s pendant 2 s à t = 5 s
    strong_gust     ascendance forte de 8 m/s pendant 1,5 s
    turbulence      turbulence de Dryden modérée (MIL-F-8785C)
    mass_mismatch   rafale, avion réel 10 % plus lourd que le modèle des correcteurs
"""

import dataclasses
from dataclasses import dataclass

import numpy as np

from sim.config import DT, DURATION, GUST_START, nominal_trim
from sim.gtm import GTM, GTMParams, dryden_turbulence, one_minus_cosine_gust

SCENARIOS = ("calm", "gust", "strong_gust", "turbulence", "mass_mismatch")


@dataclass
class Scenario:
    name: str
    params: GTMParams           # avion réel (peut différer du modèle des correcteurs)
    x0: np.ndarray              # état initial (10,)
    wind: np.ndarray            # (n_steps, 4) = [w_x, w_d, u_g, w_g]


def make_scenario(name, duration=DURATION, seed=0):
    if name not in SCENARIOS:
        raise ValueError(f"Scénario inconnu {name!r}, choisir parmi {SCENARIOS}")
    trim = nominal_trim()
    n = int(round(duration / DT))
    params, x0, wind = GTM, trim.state.copy(), np.zeros((n, 4))

    if name == "calm":
        x0[1] += 10.0                                   # 10 m plus haut
        x0[2] += 2.0                                    # 2 m/s plus vite
    if name in ("gust", "mass_mismatch"):
        wind = one_minus_cosine_gust(n, DT, GUST_START, 2.0, [0.0, 4.0])
    if name == "strong_gust":
        wind = one_minus_cosine_gust(n, DT, GUST_START, 1.5, [0.0, -8.0])   # w_g < 0 : vent vers le haut
    if name == "turbulence":
        rng = np.random.default_rng(seed)
        wind = dryden_turbulence(n, DT, rng, airspeed=trim.airspeed, altitude=trim.altitude, intensity="moderate")
    if name == "mass_mismatch":
        params = dataclasses.replace(GTM, mass0=1.1 * GTM.mass0)

    return Scenario(name, params, x0, wind)
