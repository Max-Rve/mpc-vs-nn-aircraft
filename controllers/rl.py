"""Politique apprise par renforcement (SAC, eval/train_rl.py), sans jamais voir le MPC.

Mêmes entrées que le réseau par imitation (controllers/common.features). L'acteur SAC
(couches ReLU, puis tanh sur la moyenne = action déterministe) est exporté en numpy après
l'entraînement : pas de dépendance à torch ni à stable-baselines3 à l'exécution.
"""

from pathlib import Path

import numpy as np

from controllers.common import ModelBasedController, features
from eval.env import ACTION_SCALE, OBS_CLIP
from sim.config import U_MAX, U_MIN

DEFAULT_PATH = Path(__file__).resolve().parents[1] / "models" / "rl_policy.npz"


class NumpyActor:
    def __init__(self, layers):
        self.layers = [(np.asarray(W, dtype=float), np.asarray(b, dtype=float)) for W, b in layers]

    def __call__(self, obs):
        h = obs
        for W, b in self.layers[:-1]:
            h = np.maximum(W @ h + b, 0.0)
        W, b = self.layers[-1]
        return np.tanh(W @ h + b)

    def save(self, path):
        arrays = {f"W{i}": W for i, (W, _) in enumerate(self.layers)}
        arrays |= {f"b{i}": b for i, (_, b) in enumerate(self.layers)}
        np.savez(path, n_layers=len(self.layers), **arrays)

    @classmethod
    def load(cls, path):
        d = np.load(path)
        return cls([(d[f"W{i}"], d[f"b{i}"]) for i in range(int(d["n_layers"]))])

    @classmethod
    def from_sb3(cls, model):
        """Extrait l'acteur déterministe d'un modèle SAC de stable-baselines3."""
        import torch.nn as nn
        actor = model.policy.actor
        lin = [m for m in actor.latent_pi if isinstance(m, nn.Linear)] + [actor.mu]
        return cls([(m.weight.detach().cpu().numpy(), m.bias.detach().cpu().numpy()) for m in lin])


class RLController(ModelBasedController):
    name = "rl"

    def __init__(self, path=DEFAULT_PATH, layers=None, dt=None):
        super().__init__(dt)
        if layers is None:
            if not Path(path).is_file():
                raise FileNotFoundError(f"{path} introuvable : lancer d'abord python -m eval.train_rl")
            self.actor = NumpyActor.load(path)
        else:
            self.actor = NumpyActor(layers)

    def control(self, x_bar, r, d):
        obs = np.clip(features(self.model, x_bar, r, self.u_applied_bar, d), -OBS_CLIP, OBS_CLIP)
        u = np.clip(self.model.u_trim + self.actor(obs) * ACTION_SCALE, U_MIN, U_MAX)
        return u - self.model.u_trim
