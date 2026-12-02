"""Paramètres communs à tout le projet : point de vol, pas de temps, limites de commande."""

import numpy as np

from sim.gtm import DEG, FT, GTM

DT = 0.05                   # s, période de commande (20 Hz)
SUBSTEPS = 4                # sous-pas RK4 par période (écart < 1e-4 m avec les 10 sous-pas NASA)
EAS_KT = 75.0               # kt, vitesse équivalente du palier
ALTITUDE = 800.0 * FT       # m, altitude du palier
DURATION = 40.0             # s, durée d'un épisode
GUST_START = 5.0            # s, début de la rafale

# Commandes u = [delta_e_cmd (rad), throttle_cmd (%)]
U_MIN = np.array([GTM.elevator_min, GTM.throttle_min])
U_MAX = np.array([GTM.elevator_max, GTM.throttle_max])
DU_MAX = np.array([15.0 * DEG, 20.0])   # variation maximale par pas (servo 300 deg/s ; gaz)

# Domaine de vol (contraintes souples du MPC, ETAPES.md)
ALPHA_MIN, ALPHA_MAX = -5.0 * DEG, 10.0 * DEG

# Fin d'épisode (avion considéré comme perdu)
H_ERROR_MAX = 100.0         # m
ALPHA_ABORT = (-15.0 * DEG, 20.0 * DEG)


def clip_controls(u):
    return np.clip(np.asarray(u, dtype=float), U_MIN, U_MAX)
