"""Filtres de Kalman (cours AU511 n°6) sur le modèle de prédiction, augmenté d'une perturbation d.

Modèle augmenté, d = [u_g, w_g] marche aléatoire (vent ou erreur de modèle équivalente) :
    [x_bar; d][k+1] = [[Ad, Ed], [0, I]] [x_bar; d][k] + [Bd; 0] u_bar[k] + [cd; 0]
    y[k]           = C x_bar[k] + D d[k] + bruit

- DisturbanceObserver : mesure = état réduit complet (C = I, D = 0). Utilisé dans les correcteurs
  pour estimer d et supprimer l'erreur statique (MPC « offset-free »).
- SensorEstimator : mesures NASA bruitées [V, alpha, q, theta, h] (gtm.measure) -> état complet estimé.
Gains de Kalman stationnaires (équation de Riccati discrète).
"""

import numpy as np
from scipy.linalg import solve_discrete_are

from models.prediction import N_D, N_X, PredictionModel
from sim.gtm import NOISE_STD, outputs


class _AugmentedKalman:

    def __init__(self, model: PredictionModel, C, D, Q, R):
        self.m = model
        self.n = N_X + N_D
        self.F = np.block([[model.Ad, model.Ed], [np.zeros((N_D, N_X)), np.eye(N_D)]])
        self.G = np.vstack([model.Bd, np.zeros((N_D, 2))])
        self.c = np.concatenate([model.cd, np.zeros(N_D)])
        self.H = np.hstack([C, D])
        P = solve_discrete_are(self.F.T, self.H.T, Q, R)
        self.K = P @ self.H.T @ np.linalg.inv(self.H @ P @ self.H.T + R)   # gain de correction
        self.reset()

    def reset(self, z0=None):
        self.z = np.zeros(self.n) if z0 is None else np.asarray(z0, dtype=float).copy()
        self.initialized = z0 is not None

    def _correct(self, y_dev):
        self.z = self.z + self.K @ (y_dev - self.H @ self.z)

    def predict(self, u_bar):
        self.z = self.F @ self.z + self.G @ u_bar + self.c

    @property
    def x_bar(self):
        return self.z[:N_X]

    @property
    def d(self):
        return self.z[N_X:]


class DisturbanceObserver(_AugmentedKalman):
    """Estime d à partir de l'état réduit mesuré : update(x_bar mesuré), puis predict(u_bar appliqué)."""

    # q_d / r règle la vitesse d'estimation de d. Un observateur trop rapide (q_d >= 1e-3)
    # déstabilise la boucle LQR/MPC sur le modèle non linéaire (essais du 26/11/2026).
    def __init__(self, model, q_x=1e-6, q_d=1e-4, r=1e-4):
        Q = np.diag(np.concatenate([np.full(N_X, q_x), np.full(N_D, q_d)]))
        super().__init__(model, np.eye(N_X), np.zeros((N_X, N_D)), Q, r * np.eye(N_X))

    def update(self, x_bar):
        if not self.initialized:
            self.reset(np.concatenate([x_bar, np.zeros(N_D)]))
        else:
            self._correct(x_bar)
        return self.d.copy()


class SensorEstimator(_AugmentedKalman):
    """Estime l'état complet à partir des capteurs [V, alpha, q, theta, h] (biais non modélisé)."""

    def __init__(self, model, q_x=1e-5, q_d=0.05):
        def y_state(xb):
            return outputs(model.expand(xb))

        def y_wind(d):
            return outputs(model.x_trim, np.array([0.0, 0.0, d[0], d[1]]))

        e = 1e-6
        C = np.column_stack([(y_state(e * v) - y_state(-e * v)) / (2 * e) for v in np.eye(N_X)])
        D = np.column_stack([(y_wind(e * v) - y_wind(-e * v)) / (2 * e) for v in np.eye(N_D)])
        Q = np.diag(np.concatenate([np.full(N_X, q_x), np.full(N_D, q_d)]))
        super().__init__(model, C, D, Q, np.diag(NOISE_STD**2))
        self.y0 = outputs(model.x_trim)

    def update(self, y, x_full_prev=None):
        """Corrige avec la mesure y et renvoie l'état complet estimé (10,)."""
        self._correct(np.asarray(y, dtype=float) - self.y0)
        return self.m.expand(self.x_bar, x_full_prev)
