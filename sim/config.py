"""Paramètres communs à tout le projet : point de vol, pas de temps, limites de commande."""

from functools import lru_cache

import numpy as np

from sim.gtm import DEG, FT, GTM, solve_trim

DT = 0.05                   # s, période de commande (20 Hz)
SUBSTEPS = 4                # sous-pas RK4 par période (écart < 1e-4 m avec les 10 sous-pas NASA)
EAS_KT = 75.0               # kt, vitesse équivalente du palier
ALTITUDE = 800.0 * FT       # m, altitude du palier
DURATION = 40.0             # s, durée d'une simulation
GUST_START = 5.0            # s, début de la rafale

# Commandes u = [delta_e_cmd (rad), throttle_cmd (%)]
U_MIN = np.array([GTM.elevator_min, GTM.throttle_min])
U_MAX = np.array([GTM.elevator_max, GTM.throttle_max])
DU_MAX = np.array([15.0 * DEG, 20.0])   # variation maximale par pas (servo 300 deg/s ; gaz)

# Domaine de vol (limites d'incidence et de vitesse, pour les contraintes du futur MPC)
ALPHA_MIN, ALPHA_MAX = -5.0 * DEG, 10.0 * DEG
V_MIN, V_MAX = 31.0, 68.0               # m/s, vitesse vraie à 800 ft pour 60 et 130 kt équivalents

# Fin de simulation (avion considéré comme perdu)
H_ERROR_MAX = 100.0         # m
ALPHA_ABORT = (-15.0 * DEG, 20.0 * DEG)


@lru_cache(maxsize=1)
def nominal_trim():
    """Palier à 800 ft et 75 kt : point d'équilibre et de linéarisation."""
    return solve_trim(GTM, eas_kt=EAS_KT, altitude=ALTITUDE)


def clip_controls(u):
    return np.clip(np.asarray(u, dtype=float), U_MIN, U_MAX)
