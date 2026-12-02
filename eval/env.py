"""Environnement gymnasium pour le RL : le même GTM non linéaire et les mêmes scénarios que les autres correcteurs.

Observation : controllers/common.features (13 valeurs normalisées, bornées à ±10), avec le même
observateur de perturbation que le MPC et le réseau par imitation (entrées identiques, comparaison juste).
Action a ∈ [-1, 1]^2 : u = u_trim + a * ACTION_SCALE, puis saturation des commandes.
Récompense ∈ (0, 1], à deux échelles pour guider l'agent même loin de la trajectoire :
    r = 0.5 exp(-c_fin) + 0.5 exp(-c_large) - pénalité de variation (r reste > 0)
    c_fin   = (Δh / 5 m)^2  + (ΔV / 1 m/s)^2 + 0.1 (q / 0.1 rad/s)^2
    c_large = (Δh / 30 m)^2 + (ΔV / 5 m/s)^2
(Une première version avec c_fin seul ne donnait presque aucun signal à plus de 15 m de la consigne :
l'agent restait à ~40 m d'erreur après 60 000 interactions.)
La récompense reste positive tant que l'avion vole, donc une fin anticipée (avion perdu : |Δh| > 100 m
ou incidence hors domaine) prive l'agent de toutes les récompenses futures.

Programme d'apprentissage progressif (set_stage) :
    0  air calme, état initial perturbé
    1  + rafales, ascendances fortes, erreur de masse
    2  scénario complet 'train_mix' (avec turbulence)
"""

import gymnasium as gym
import numpy as np

from controllers.common import ModelBasedController
from scenarios import make_episode
from sim.config import ALPHA_ABORT, H_ERROR_MAX, SUBSTEPS, clip_controls
from sim.gtm import DEG, NonlinearPlant, air_data

ACTION_SCALE = np.array([10.0 * DEG, 50.0])
OBS_CLIP = 10.0
RL_VAL_SEED_OFFSET = 600_000          # graines de validation pendant l'entraînement (plage 'train')
STAGE_KINDS = {0: ["calm"], 1: ["calm", "gust", "strong_gust", "mass_mismatch"], 2: ["train_mix"]}
DU_SCALE = np.array([0.02, 5.0])


class _Features(ModelBasedController):
    """Observateur + calcul des caractéristiques (aucune loi de commande)."""

    name = "features"


class GustRejectionEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, stage=2, duration=30.0, seed=0, fixed_seeds=None, scenario=None):
        super().__init__()
        self.observation_space = gym.spaces.Box(-OBS_CLIP, OBS_CLIP, (13,), dtype=np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (2,), dtype=np.float32)
        self.stage, self.duration = stage, duration
        self.scenario = scenario                          # impose un scénario (évaluation)
        self.fixed_seeds = list(fixed_seeds) if fixed_seeds is not None else None
        self.rng = np.random.default_rng(seed)
        self.feat = _Features()
        self.u_trim = self.feat.model.u_trim
        self._i_fixed = 0

    def set_stage(self, stage):
        self.stage = int(stage)

    def _next_episode(self):
        if self.fixed_seeds is not None:
            s = self.fixed_seeds[self._i_fixed % len(self.fixed_seeds)]
            self._i_fixed += 1
        else:
            s = int(self.rng.integers(0, 400_000))        # graines d'entraînement, hors validation
        name = self.scenario or str(self.rng.choice(STAGE_KINDS[self.stage]))
        return make_episode(name, s, self.duration)

    def _obs(self):
        f = self.feat.features(self.x, self.x_ref)
        return np.clip(f, -OBS_CLIP, OBS_CLIP).astype(np.float32)

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        self.ep = self._next_episode()
        self.plant = NonlinearPlant(self.ep.params, self.ep.trim, self.ep.dt, SUBSTEPS, fuel_burn=True)
        self.x = self.plant.reset(self.ep.x0)
        self.x_ref = self.ep.trim.state
        self.k = 0
        self.u_prev = self.u_trim.copy()
        self.feat.reset()
        return self._obs(), {"scenario": self.ep.name, "seed": self.ep.seed, **self.ep.info}

    def step(self, action):
        u = clip_controls(self.u_trim + np.asarray(action, dtype=float) * ACTION_SCALE)
        self.feat.notify_applied(u)
        self.x = self.plant.step(u, self.ep.wind[self.k])
        self.k += 1
        V, a = air_data(self.x, self.ep.wind[min(self.k, self.ep.n_steps - 1)])
        V_ref, _ = air_data(self.x_ref, np.zeros(4))
        dh, dV, q = self.x[1] - self.x_ref[1], V - V_ref, self.x[4]

        c_fine = (dh / 5.0) ** 2 + (dV / 1.0) ** 2 + 0.1 * (q / 0.1) ** 2
        c_large = (dh / 30.0) ** 2 + (dV / 5.0) ** 2
        rate = np.sum(((u - self.u_prev) / DU_SCALE) ** 2)
        reward = float((0.5 * np.exp(-c_fine) + 0.5 * np.exp(-c_large)) * np.exp(-0.02 * rate))
        self.u_prev = u

        lost = (not np.all(np.isfinite(self.x)) or abs(dh) > H_ERROR_MAX
                or not ALPHA_ABORT[0] < a < ALPHA_ABORT[1])
        truncated = self.k >= self.ep.n_steps
        obs = self._obs() if not lost else np.zeros(13, dtype=np.float32)
        return obs, reward, bool(lost), bool(truncated and not lost), {"dh": dh, "dV": dV}
