"""Contrôleur MLP entraîné à imiter le MPC (poids : python -m training.train_mlp).

Il utilise le même observateur et la même cible stationnaire que le MPC : seul le problème
d'optimisation est remplacé par le réseau. Les limites d'amplitude et de variation des commandes sont
appliquées en sortie ; les limites sur alpha et V ne sont PAS garanties.
"""

import numpy as np

from controllers.common import ModelBasedController, steady_state_target
from controllers.mpc import limit
from models.mlp import MLP


def features(model, x_bar, r, d, u_prev_bar):
    x_s, u_s = steady_state_target(model, d, r)
    return np.concatenate([x_bar - x_s, u_prev_bar - u_s, d]), u_s


class NeuralController(ModelBasedController):
    name = "mlp"

    def __init__(self, net=None):
        super().__init__()
        self.net = MLP.load() if net is None else net

    def control(self, x_bar, r, d):
        z, u_s = features(self.model, x_bar, r, d, self.u_applied_bar)
        return limit(u_s + self.net.predict(z), self.u_applied_bar, self.model.u_trim)
