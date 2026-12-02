"""Briques partagées par les correcteurs : poids, observateur de perturbation, cible stationnaire,
caractéristiques d'entrée des réseaux de neurones.

Suivi sans erreur statique (offset-free) : à chaque pas, l'observateur de Kalman augmenté estime la
perturbation équivalente d (vent, erreur de masse...), puis on calcule l'état et la commande
stationnaires (x_s, u_s) qui donnent h = h_ref et V = V_ref malgré d. Les correcteurs régulent
x_bar - x_s et u_bar - u_s.
"""

import numpy as np

from controllers.base import Controller
from models.estimator import DisturbanceObserver
from models.prediction import N_D, N_U, N_X, prediction_model

# Poids du critère quadratique (communs au LQR et au MPC) : 1 / (écart toléré)^2
W_H = 1.0 / 2.0**2           # altitude, 2 m
W_V = 1.0 / 0.5**2           # vitesse air, 0.5 m/s
W_Q = 0.1 / 0.1**2           # vitesse de tangage, 0.1 rad/s (amortissement)
W_REG = 1e-4                 # petite régularisation sur tous les états
R_U = np.diag([1.0 / 0.1**2, 1.0 / 20.0**2])        # profondeur 0.1 rad, gaz 20 %
S_DU = np.diag([1.0 / 0.02**2, 1.0 / 5.0**2])       # variation par pas : 0.02 rad, 5 %


def state_weight(model):
    C_h = np.eye(N_X)[0]
    C_q = np.eye(N_X)[3]
    return (W_H * np.outer(C_h, C_h) + W_V * np.outer(model.C_V, model.C_V)
            + W_Q * np.outer(C_q, C_q) + W_REG * np.eye(N_X))


def steady_state_target(model, d, r):
    """(x_s, u_s) tels que x_s = Ad x_s + Bd u_s + Ed d + cd, h_s = r[0], V_s = r[1]."""
    C_h = np.eye(N_X)[0]
    M = np.block([
        [model.Ad - np.eye(N_X), model.Bd],
        [C_h[None, :], np.zeros((1, N_U))],
        [model.C_V[None, :], np.zeros((1, N_U))],
    ])
    rhs = np.concatenate([-(model.Ed @ d + model.cd), [r[0], r[1] - model.D_V @ d]])
    z = np.linalg.lstsq(M, rhs, rcond=None)[0]
    return z[:N_X], z[N_X:]


# Entrées des réseaux de neurones (imitation et RL) : écarts normalisés par des échelles fixes
FEATURE_NAMES = ("e_h", "e_V", "u", "w", "q", "theta", "delta_e", "eta1", "eta2",
                 "u_prev_de", "u_prev_thr", "d_u", "d_w")
FEATURE_SCALE = np.array([5.0, 1.0, 2.0, 1.0, 0.1, 0.05, 0.05, 30.0, 30.0, 0.05, 20.0, 2.0, 2.0])


def features(model, x_bar, r, u_prev_bar, d):
    e_h = x_bar[0] - r[0]
    e_V = model.C_V @ x_bar + model.D_V @ d - r[1]
    f = np.concatenate([[e_h, e_V], x_bar[1:], u_prev_bar, d])
    return f / FEATURE_SCALE


class ModelBasedController(Controller):
    """Base des correcteurs : réduction de l'état, observateur de d, mémorisation de la commande appliquée."""

    name = "model_based"

    def __init__(self, dt=None):
        self.model = prediction_model() if dt is None else prediction_model(dt)
        self.observer = DisturbanceObserver(self.model)
        self.reset()

    def reset(self):
        self.observer.reset()
        self.u_applied_bar = np.zeros(N_U)
        self.d = np.zeros(N_D)

    def notify_applied(self, u):
        """Commande réellement appliquée au pas courant (après saturation, ou celle d'un autre pilote)."""
        self.u_applied_bar = np.asarray(u, dtype=float) - self.model.u_trim

    def _observe(self, x, x_ref):
        """Met à jour l'observateur ; renvoie x_bar, la consigne r = [h, V] et d estimé."""
        x_bar = self.model.reduce(x)
        if self.observer.initialized:
            self.observer.predict(self.u_applied_bar)
        self.d = self.observer.update(x_bar)
        return x_bar, self.model.output_deviation(x_ref), self.d

    def features(self, x, x_ref):
        """Observe et renvoie le vecteur d'entrée normalisé des réseaux de neurones."""
        x_bar, r, d = self._observe(x, x_ref)
        return features(self.model, x_bar, r, self.u_applied_bar, d)

    def step(self, x, x_ref):
        x_bar, r, d = self._observe(x, x_ref)
        # entrées qu'un réseau verrait dans cet état (utilisées pour générer les données d'imitation)
        self.last_features = features(self.model, x_bar, r, self.u_applied_bar, d)
        u = self.model.u_trim + self.control(x_bar, r, d)
        self.u_applied_bar = u - self.model.u_trim       # remplacé par notify_applied si appelé
        return u

    def control(self, x_bar, r, d):
        """Commande en écart au trim (à définir dans les classes filles)."""
        raise NotImplementedError
