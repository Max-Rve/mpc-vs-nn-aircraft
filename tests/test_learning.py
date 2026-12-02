"""Vérifications des briques d'apprentissage (sans entraînement) : interface, bornes, cohérence des entrées."""

import numpy as np

from controllers.common import FEATURE_NAMES
from controllers.imitation import ImitationController
from controllers.mpc import MPC
from controllers.rl import RLController
from eval.env import ACTION_SCALE, GustRejectionEnv
from eval.run import run
from scenarios import make_episode
from sim.config import U_MAX, U_MIN


def _random_layers(rng, sizes):
    return [(rng.normal(0, 0.3, (o, i)), np.zeros(o)) for i, o in zip(sizes[:-1], sizes[1:])]


def test_networks_respect_interface_and_bounds():
    rng = np.random.default_rng(0)
    layers = _random_layers(rng, [len(FEATURE_NAMES), 16, 16, 2])
    for c in (ImitationController(layers=layers), RLController(layers=layers)):
        log = run(c, make_episode("gust", 3, duration=5.0))
        assert np.all(log.u >= U_MIN - 1e-12) and np.all(log.u <= U_MAX + 1e-12)


def test_env_observation_matches_controller_features():
    """L'observation du RL = les entrées vues par les correcteurs dans le même état."""
    env = GustRejectionEnv(stage=1, seed=4)
    obs, _ = env.reset()
    mpc = MPC()
    mpc.reset()
    x, x_ref = env.x.copy(), env.x_ref
    for _ in range(20):
        u = mpc.step(x, x_ref)
        assert np.allclose(np.clip(mpc.last_features, -10, 10), obs, atol=1e-5)
        mpc.notify_applied(u)
        obs, _, term, _, _ = env.step((u - env.u_trim) / ACTION_SCALE)
        x = env.x.copy()
        assert not term
