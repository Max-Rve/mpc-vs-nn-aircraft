"""Réseau de neurones entraîné hors ligne à imiter le MPC (data/train_imitation.py).

Entrées : caractéristiques normalisées de controllers/common.features (écarts d'altitude et de vitesse,
état réduit, commande précédente, perturbation estimée par le même observateur que le MPC).
Sortie : [delta_e, gaz] absolus, bornés par construction : u = U_MIN + (U_MAX - U_MIN) (tanh(z) + 1) / 2.
L'inférence se fait en numpy (pas de dépendance à torch à l'exécution, temps de calcul minimal).
"""

from pathlib import Path

import numpy as np

from controllers.common import ModelBasedController, features
from sim.config import U_MAX, U_MIN

DEFAULT_PATH = Path(__file__).resolve().parents[1] / "models" / "imitation.npz"


def output_map(z):
    return U_MIN + (U_MAX - U_MIN) * (np.tanh(z) + 1.0) / 2.0


class NumpyMLP:
    """Perceptron multicouche tanh, poids [(W1, b1), ..., (Wn, bn)]."""

    def __init__(self, layers):
        self.layers = [(np.asarray(W, dtype=float), np.asarray(b, dtype=float)) for W, b in layers]

    def __call__(self, f):
        h = f
        for W, b in self.layers[:-1]:
            h = np.tanh(W @ h + b)
        W, b = self.layers[-1]
        return output_map(W @ h + b)

    def save(self, path, **meta):
        arrays = {f"W{i}": W for i, (W, _) in enumerate(self.layers)}
        arrays |= {f"b{i}": b for i, (_, b) in enumerate(self.layers)}
        np.savez(path, n_layers=len(self.layers), **arrays, **{k: np.asarray(v) for k, v in meta.items()})

    @classmethod
    def load(cls, path):
        d = np.load(path)
        n = int(d["n_layers"])
        return cls([(d[f"W{i}"], d[f"b{i}"]) for i in range(n)])


class ImitationController(ModelBasedController):
    name = "imitation"

    def __init__(self, path=DEFAULT_PATH, layers=None, dt=None):
        super().__init__(dt)
        if layers is None:
            if not Path(path).is_file():
                raise FileNotFoundError(f"{path} introuvable : lancer d'abord python -m data.train_imitation")
            self.net = NumpyMLP.load(path)
        else:
            self.net = NumpyMLP(layers)

    def control(self, x_bar, r, d):
        f = features(self.model, x_bar, r, self.u_applied_bar, d)
        return self.net(f) - self.model.u_trim
