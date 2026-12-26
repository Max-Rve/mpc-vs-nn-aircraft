"""Vérifications du MPC et du MLP."""

import numpy as np

from controllers.mpc import MPC
from controllers.neural import NeuralController
from sim.config import DU_MAX, U_MAX, U_MIN
from sim.run import run
from sim.scenarios import SCENARIOS, make_scenario


def test_mpc_equals_lqr_when_no_constraint_is_active():
    c = MPC()
    xi = np.array([0.1, 0.05, 0.02, 0.0, 0.0, 0.0, 0.0, 0.0])
    u = c.solve(xi, np.zeros(2), np.zeros(2), np.zeros(2))
    from controllers.common import steady_state_target
    x_s, u_s = steady_state_target(c.model, np.zeros(2), np.zeros(2))
    u_lqr = u_s - c.K_unconstrained @ np.concatenate([xi - x_s, -u_s])
    assert np.allclose(u, u_lqr, atol=1e-3)


def test_closed_loop_respects_input_limits():
    for make in (MPC, NeuralController):
        for name in SCENARIOS:
            c = make()
            log = run(c, make_scenario(name))
            assert not log["diverged"], (c.name, name)
            assert np.all(log["u"] >= U_MIN - 1e-9) and np.all(log["u"] <= U_MAX + 1e-9)
            assert np.all(np.abs(np.diff(log["u"], axis=0)) <= DU_MAX + 1e-9)
            assert getattr(c, "n_failures", 0) == 0
