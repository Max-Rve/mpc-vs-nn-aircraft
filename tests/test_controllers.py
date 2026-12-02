"""Vérifications du LQR."""

import numpy as np

from controllers.common import steady_state_target
from controllers.lqr import LQR
from models.prediction import prediction_model
from sim.config import U_MAX, U_MIN
from sim.run import run
from sim.scenarios import make_scenario


def test_steady_state_target_is_equilibrium():
    m = prediction_model()
    d = np.array([0.5, -1.0])
    x_s, u_s = steady_state_target(m, d, np.array([2.0, 0.5]))
    assert np.allclose(m.Ad @ x_s + m.Bd @ u_s + m.Ed @ d + m.cd, x_s, atol=1e-8)
    assert abs(x_s[0] - 2.0) < 1e-8 and abs(m.C_V @ x_s + m.D_V @ d - 0.5) < 1e-8


def test_lqr_rejects_gust_without_offset():
    log = run(LQR(), make_scenario("gust"))
    assert not log["diverged"]
    assert abs(log["x"][-1, 1] - log["x_ref"][1]) < 0.1 and abs(log["V"][-1] - log["V"][0]) < 0.2
    assert np.all(log["u"] >= U_MIN - 1e-9) and np.all(log["u"] <= U_MAX + 1e-9)


def test_lqr_stable_on_perturbations():
    for name in ("gust", "turbulence", "mass_mismatch"):
        assert not run(LQR(), make_scenario(name))["diverged"]
