"""LQR discret (cours AU511 n°6) avec observateur de perturbation : référence simple sans contraintes.

u_bar = u_s - K (x_bar - x_s),  K et P issus de l'équation de Riccati discrète avec les mêmes poids
que le MPC (sans le terme de variation de commande). Le MPC réutilise P comme coût terminal.
"""

import numpy as np
from scipy.linalg import solve_discrete_are

from controllers.common import R_U, ModelBasedController, state_weight, steady_state_target
from sim.config import U_MAX, U_MIN


def lqr_gain(model, Q=None, R=R_U):
    Q = state_weight(model) if Q is None else Q
    P = solve_discrete_are(model.Ad, model.Bd, Q, R)
    K = np.linalg.solve(R + model.Bd.T @ P @ model.Bd, model.Bd.T @ P @ model.Ad)
    return K, P


class LQR(ModelBasedController):
    name = "lqr"

    def __init__(self, dt=None):
        super().__init__(dt)
        self.K, self.P = lqr_gain(self.model)

    def control(self, x_bar, r, d):
        x_s, u_s = steady_state_target(self.model, d, r)
        u_bar = u_s - self.K @ (x_bar - x_s)
        return np.clip(u_bar, U_MIN - self.model.u_trim, U_MAX - self.model.u_trim)
