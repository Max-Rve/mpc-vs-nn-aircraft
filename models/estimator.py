"""Observateur de perturbation (filtre de Kalman, cours AU511 n°6) sur le modèle de prédiction.

Modèle augmenté, d = [u_g, w_g] marche aléatoire (vent ou erreur de modèle équivalente) :
    [x_bar; d][k+1] = [[Ad, Ed], [0, I]] [x_bar; d][k] + [Bd; 0] u_bar[k] + [cd; 0]
    y[k]           = x_bar[k] + bruit                (on mesure l'état réduit)
Gain de Kalman stationnaire (équation de Riccati discrète). Le LQR et le MPC utilisent d estimé
pour supprimer l'erreur statique (MPC « offset-free »).
"""

import numpy as np
from scipy.linalg import solve_discrete_are

from models.prediction import N_D, N_X


class DisturbanceObserver:
    """update(x_bar mesuré) renvoie d estimé, puis predict(u_bar appliqué) avance d'un pas.

    q_d / r règle la vitesse d'estimation de d. Un observateur trop rapide (q_d >= 1e-3)
    déstabilise la boucle LQR/MPC sur le modèle non linéaire (essais du 26/11/2026).
    """

    def __init__(self, model, q_x=1e-6, q_d=1e-4, r=1e-4):
        self.F = np.block([[model.Ad, model.Ed], [np.zeros((N_D, N_X)), np.eye(N_D)]])
        self.G = np.vstack([model.Bd, np.zeros((N_D, 2))])
        self.c = np.concatenate([model.cd, np.zeros(N_D)])
        self.H = np.hstack([np.eye(N_X), np.zeros((N_X, N_D))])
        Q = np.diag(np.concatenate([np.full(N_X, q_x), np.full(N_D, q_d)]))
        R = r * np.eye(N_X)
        P = solve_discrete_are(self.F.T, self.H.T, Q, R)
        self.K = P @ self.H.T @ np.linalg.inv(self.H @ P @ self.H.T + R)
        self.reset()

    def reset(self):
        self.z = np.zeros(N_X + N_D)          # [x_bar estimé, d estimé]
        self.initialized = False

    def update(self, x_bar):
        if not self.initialized:
            self.z = np.concatenate([x_bar, np.zeros(N_D)])
            self.initialized = True
        else:
            self.z = self.z + self.K @ (x_bar - self.H @ self.z)
        return self.z[N_X:].copy()

    def predict(self, u_bar):
        self.z = self.F @ self.z + self.G @ u_bar + self.c
