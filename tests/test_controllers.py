"""Vérifications des correcteurs à base de modèle (LQR, MPC)."""

import numpy as np

from controllers.common import steady_state_target
from controllers.lqr import LQR
from controllers.mpc import MPC
from eval.metrics import compute_metrics
from eval.run import run
from models.prediction import prediction_model
from scenarios import make_episode, seeds
from sim.config import DU_MAX, U_MAX, U_MIN
from sim.gtm import LinearPlant


def test_steady_state_target_is_equilibrium():
    m = prediction_model()
    d = np.array([0.5, -1.0])
    x_s, u_s = steady_state_target(m, d, np.array([2.0, 0.5]))
    assert np.allclose(m.Ad @ x_s + m.Bd @ u_s + m.Ed @ d + m.cd, x_s, atol=1e-8)
    assert abs(x_s[0] - 2.0) < 1e-8 and abs(m.C_V @ x_s + m.D_V @ d - 0.5) < 1e-8


def test_unconstrained_mpc_equals_lqr():
    """Sans contraintes ni pénalité de variation, le MPC (coût terminal de Riccati) = LQR."""
    ep = make_episode("calm", 5)
    us = []
    for c in (MPC(rate_weight=None, constraints=False), LQR()):
        plant = LinearPlant(ep.params, ep.trim)
        x = plant.reset(ep.x0)
        c.reset()
        u_hist = []
        for _ in range(100):
            u = c.step(x, ep.trim.state)
            u_hist.append(u)
            x = plant.step(u)
        us.append(np.array(u_hist))
    assert np.max(np.abs(us[0] - us[1]) / np.array([0.05, 20.0])) < 1e-4


def test_mpc_rejects_gust_without_offset():
    log = run(MPC(), make_episode("gust", seeds("test", 1)[0]))
    m = compute_metrics(log)
    assert not m["diverged"]
    assert m["final_abs_dh"] < 0.1 and abs(log.V[-1] - log.V[0]) < 0.2
    assert np.all(log.u >= U_MIN - 1e-9) and np.all(log.u <= U_MAX + 1e-9)
    assert np.all(np.abs(np.diff(log.u, axis=0)) <= DU_MAX + 1e-6)
    assert m["comp_p99_ms"] < 50.0


def test_lqr_stable_on_all_test_scenarios():
    for name in ("gust", "turbulence", "mass_mismatch", "sensor_noise"):
        assert not run(LQR(), make_episode(name, seeds("test", 1)[0])).diverged
