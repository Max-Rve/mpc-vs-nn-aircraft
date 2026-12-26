"""Briques partagées par le LQR et le MPC : poids, cible stationnaire, observateur de perturbation.

Suivi sans erreur statique (offset-free) : à chaque pas, l'observateur de Kalman augmenté estime la
perturbation équivalente d (vent, erreur de masse...), puis on calcule l'état et la commande
stationnaires (x_s, u_s) qui donnent h = h_ref et V = V_ref malgré d. Les correcteurs régulent
x_bar - x_s et u_bar - u_s.
"""

import numpy as np

from models.estimator import DisturbanceObserver
from models.prediction import N_D, N_U, N_X, prediction_model

# Erreur d'altitude maximale vue par les correcteurs : une grande erreur devient une montée ou une
# descente progressive (sinon l'avion monte trop fort, perd sa vitesse et sort du modèle linéaire)
H_ERROR_LIMIT = 15.0         # m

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


class ModelBasedController:
    """Base du LQR et du MPC : réduction de l'état, observateur de d, mémorisation de la commande appliquée.

    Interface commune : u = step(x, x_ref), avec x et x_ref des états GTM complets (10,).
    """

    name = "model_based"

    def __init__(self):
        self.model = prediction_model()
        self.observer = DisturbanceObserver(self.model)
        self.reset()

    def reset(self):
        self.observer.reset()
        self.u_applied_bar = np.zeros(N_U)
        self.d = np.zeros(N_D)

    def notify_applied(self, u):
        """Commande réellement appliquée au pas courant (après saturation)."""
        self.u_applied_bar = np.asarray(u, dtype=float) - self.model.u_trim

    def step(self, x, x_ref):
        x_bar = self.model.reduce(x)
        if self.observer.initialized:
            self.observer.predict(self.u_applied_bar)
        self.d = self.observer.update(x_bar)
        r = self.reference(x_bar, self.model.output_deviation(x_ref))

        u = self.model.u_trim + self.control(x_bar, r, self.d)
        self.u_applied_bar = u - self.model.u_trim       # remplacé par notify_applied si appelé
        return u

    def reference(self, x_bar, r):
        """Consigne [h, V] limitée autour de l'altitude actuelle (commune au LQR, au MPC et au MLP)."""
        return np.array([np.clip(r[0], x_bar[0] - H_ERROR_LIMIT, x_bar[0] + H_ERROR_LIMIT), r[1]])

    def control(self, x_bar, r, d):
        """Commande en écart au trim (à définir dans les classes filles)."""
        raise NotImplementedError
