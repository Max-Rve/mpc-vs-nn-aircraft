"""Indicateurs de comparaison, identiques pour tous les correcteurs (fiche navette, ETAPES.md §10).

Précision     |dh| max, RMSE altitude et vitesse, |dV| max
Retour        temps entre le début de la rafale et le dernier instant hors de ±0,5 m / ±1 kt
Commande      effort sum |u - u_trim|^2 et douceur sum |du|^2 (commandes normalisées), saturations
Contraintes   temps passé hors du domaine d'incidence [-5°, 10°], incidence max
Calcul        temps du correcteur par pas : moyenne, p95, p99, max (ms)
"""

import numpy as np

from models.prediction import prediction_model
from sim.config import ALPHA_MAX, ALPHA_MIN, GUST_START, U_MAX, U_MIN
from sim.gtm import DEG, KNOT, air_data

H_BAND, V_BAND = 0.5, 1.0 * KNOT
U_SCALE = np.array([0.05, 20.0])


def recovery_time(t, err, band, t0=GUST_START):
    """Temps après t0 jusqu'au dernier instant où |err| > band (0 si jamais dehors, nan si pas revenu)."""
    out = np.abs(err) > band
    after = t >= t0
    if not np.any(out & after):
        return 0.0
    if out[-1]:
        return np.nan
    return float(t[np.flatnonzero(out & after)[-1]] - t0)


def compute_metrics(log):
    m = prediction_model()
    dt = log.t[1] - log.t[0] if len(log.t) > 1 else 0.05
    V_ref, _ = air_data(log.x_ref, np.zeros(4))
    dh = log.x[:, 1] - log.x_ref[1]
    dV = log.V - V_ref
    u_bar = (log.u - m.u_trim) / U_SCALE
    du = np.diff(np.vstack([m.u_trim, log.u]), axis=0) / U_SCALE
    out_alpha = (log.alpha < ALPHA_MIN) | (log.alpha > ALPHA_MAX)
    sat = np.isclose(log.u, U_MIN) | np.isclose(log.u, U_MAX)
    ct = log.comp_time * 1e3 if len(log.comp_time) else np.zeros(1)
    return {
        "controller": log.controller,
        "scenario": log.scenario,
        "seed": log.seed,
        "diverged": bool(log.diverged),
        "max_abs_dh": float(np.max(np.abs(dh))),
        "rmse_h": float(np.sqrt(np.mean(dh**2))),
        "max_abs_dV": float(np.max(np.abs(dV))),
        "rmse_V": float(np.sqrt(np.mean(dV**2))),
        "final_abs_dh": float(abs(dh[-1])),
        "recovery_h": recovery_time(log.t, dh, H_BAND),
        "recovery_V": recovery_time(log.t, dV, V_BAND),
        "effort": float(np.sum(u_bar**2) * dt),
        "smoothness": float(np.sum(du**2)),
        "saturation_time_de": float(np.sum(sat[:, 0]) * dt),
        "saturation_time_thr": float(np.sum(sat[:, 1]) * dt),
        "alpha_max_deg": float(np.max(log.alpha) / DEG),
        "alpha_violation_time": float(np.sum(out_alpha) * dt),
        "comp_mean_ms": float(np.mean(ct)),
        "comp_p95_ms": float(np.percentile(ct, 95)),
        "comp_p99_ms": float(np.percentile(ct, 99)),
        "comp_max_ms": float(np.max(ct)),
    }
