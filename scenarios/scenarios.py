"""Scénarios : l'avion vole en palier au trim et une perturbation l'écarte de sa trajectoire.

Un épisode est entièrement déterminé par (nom, graine) : vent, paramètres de l'avion, état initial.
Les graines d'entraînement et de test sont disjointes (seeds()).

    calm             air calme, état initial perturbé
    gust             rafale « 1 - cos » (verticale 2 à 6 m/s, horizontale ±2 m/s, 1 à 4 s) à t = 5 s
    strong_gust      ascendance brève et forte (6 à 9 m/s, 1 à 2 s) : l'incidence dépasse 10°
    turbulence       turbulence de Dryden (MIL-F-8785C), légère ou modérée
    gust_turbulence  rafale + turbulence
    mass_mismatch    rafale, avion réel plus lourd ou plus léger (masse, Iyy, centrage) que le modèle
    sensor_noise     rafale, l'état est estimé à partir des capteurs bruités (bruit NASA)
    train_mix        tirage aléatoire parmi les cas précédents + état initial perturbé (entraînement)
"""

import dataclasses
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from sim.config import ALTITUDE, DT, DURATION, EAS_KT, GUST_START
from sim.gtm import GTM, GTMParams, Trim, dryden_turbulence, one_minus_cosine_gust, solve_trim

SCENARIOS = ("calm", "gust", "strong_gust", "turbulence", "gust_turbulence", "mass_mismatch", "sensor_noise", "train_mix")
TEST_SCENARIOS = ("gust", "strong_gust", "turbulence", "gust_turbulence", "mass_mismatch", "sensor_noise")
TEST_SEED_OFFSET = 1_000_000


def seeds(split, n):
    """n graines du jeu 'train' ou 'test' (jamais les mêmes)."""
    base = {"train": 0, "test": TEST_SEED_OFFSET}[split]
    return list(range(base, base + n))


@lru_cache(maxsize=1)
def nominal_trim() -> Trim:
    return solve_trim(GTM, eas_kt=EAS_KT, altitude=ALTITUDE)


@dataclass
class Episode:
    name: str
    seed: int
    dt: float
    n_steps: int
    params: GTMParams           # avion réel (peut différer du modèle nominal)
    trim: Trim                  # trim nominal : consigne et point de linéarisation des correcteurs
    x0: np.ndarray              # état initial (10,)
    wind: np.ndarray            # (n_steps, 4) = [w_x, w_d, u_g, w_g]
    sensor_noise: bool
    info: dict


def _gust(rng, n):
    w_g = rng.uniform(2.0, 6.0) * rng.choice([-1.0, 1.0])
    u_g = rng.uniform(-2.0, 2.0)
    duration = rng.uniform(1.0, 4.0)
    info = {"gust_w": w_g, "gust_u": u_g, "gust_duration": duration}
    return one_minus_cosine_gust(n, DT, GUST_START, duration, [u_g, w_g]), info


def _strong_gust(rng, n):
    w_g = -rng.uniform(6.0, 9.0)                 # w_g < 0 : vent vers le haut, l'incidence augmente
    duration = rng.uniform(1.0, 2.0)
    info = {"gust_w": w_g, "gust_u": 0.0, "gust_duration": duration}
    return one_minus_cosine_gust(n, DT, GUST_START, duration, [0.0, w_g]), info


def _turbulence(rng, n, trim):
    intensity = str(rng.choice(["light", "moderate"]))
    wind = dryden_turbulence(n, DT, rng, airspeed=trim.airspeed, altitude=trim.altitude, intensity=intensity)
    return wind, {"turbulence": intensity}


def _mismatch(rng):
    factors = {"mass": rng.uniform(0.9, 1.1), "Iyy": rng.uniform(0.9, 1.1), "cg_dx": rng.uniform(-0.01, 0.01)}
    cg0 = np.array(GTM.cg0, dtype=float)
    cg0[0] += factors["cg_dx"]
    params = dataclasses.replace(GTM, mass0=GTM.mass0 * factors["mass"], Iyy0=GTM.Iyy0 * factors["Iyy"], cg0=cg0)
    return params, factors


def _initial_perturbation(rng):
    """Écart initial au trim sur (h, u, w, q, theta)."""
    dx = np.zeros(10)
    dx[1:6] = rng.uniform(-1.0, 1.0, 5) * np.array([10.0, 2.0, 1.0, 0.05, 0.03])
    return dx


def make_episode(name, seed, duration=DURATION) -> Episode:
    if name not in SCENARIOS:
        raise ValueError(f"Scénario inconnu {name!r}, choisir parmi {SCENARIOS}")
    rng = np.random.default_rng(seed)
    trim = nominal_trim()
    n = int(round(duration / DT))
    wind, params, x0, noise, info = np.zeros((n, 4)), GTM, trim.state.copy(), False, {}

    kind = name
    if name == "train_mix":
        kind = str(rng.choice(["calm", "gust", "strong_gust", "turbulence", "gust_turbulence", "mass_mismatch"]))
        x0 = x0 + _initial_perturbation(rng)
    elif name == "calm":
        x0 = x0 + _initial_perturbation(rng)
    info["kind"] = kind

    if kind in ("gust", "gust_turbulence", "mass_mismatch", "sensor_noise"):
        w, i = _gust(rng, n)
        wind, info = wind + w, info | i
    if kind == "strong_gust":
        w, i = _strong_gust(rng, n)
        wind, info = wind + w, info | i
    if kind in ("turbulence", "gust_turbulence"):
        w, i = _turbulence(rng, n, trim)
        wind, info = wind + w, info | i
    if kind == "mass_mismatch":
        params, i = _mismatch(rng)
        info |= i
    if kind == "sensor_noise":
        noise = True

    return Episode(name, int(seed), DT, n, params, trim, x0, wind, noise, info)
