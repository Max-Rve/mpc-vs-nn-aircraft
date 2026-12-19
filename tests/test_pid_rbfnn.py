"""Vérifications du PID non linéaire + RBFNN (sujet IN511 adapté au GTM)."""

import numpy as np

from controllers.pid_rbfnn import PID, RBFNN, PIDRBFNN
from sim.config import U_MAX, U_MIN, nominal_trim
from sim.run import run
from sim.scenarios import SCENARIOS, make_scenario


def test_trim_is_held_in_calm_air():
    """Au trim, en air calme, la commande est celle du trim (inversion du modèle exacte)."""
    t = nominal_trim()
    u = PID().step(t.state, t.state)
    assert abs(u[0] - t.controls[0]) < 1e-3 and abs(u[1] - t.controls[1]) < 0.1


def test_rbfnn_estimate_follows_the_error_derivative():
    """Éq. (11) : si e_v augmente (perturbation non compensée), D_hat devient positif."""
    nn = RBFNN(r_p=1.0, r_v=1.0, alpha=1.0)
    nn.step(0.0, 0.0)
    nn.step(0.0, 0.5)
    assert nn.step(0.0, 0.5) > 0.0


def test_pid_alone_has_no_learning():
    """bel = 0 avec des poids nuls : la sortie des réseaux reste nulle, c'est le PID seul."""
    ctrl = PID()
    run(ctrl, make_scenario("gust"))
    assert np.all(ctrl.nn_h.W == 0.0) and np.all(ctrl.nn_V.W == 0.0)
    assert np.all(ctrl.D_hat == 0.0)


def test_pid_rbfnn_rejects_gust_without_offset():
    ctrl = PIDRBFNN()
    log = run(ctrl, make_scenario("gust"))
    assert not log["diverged"]
    assert np.any(ctrl.nn_h.W != 0.0)                       # le réseau a appris
    assert abs(log["x"][-1, 1] - log["x_ref"][1]) < 0.1 and abs(log["V"][-1] - log["V"][0]) < 0.2
    assert np.all(log["u"] >= U_MIN - 1e-9) and np.all(log["u"] <= U_MAX + 1e-9)


def test_pid_and_pid_rbfnn_stable_on_all_scenarios():
    for name in SCENARIOS:
        for ctrl in (PID(), PIDRBFNN()):
            assert not run(ctrl, make_scenario(name))["diverged"], (ctrl.name, name)
