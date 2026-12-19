"""Vérifications de la commande par réseaux RBF adaptatifs seuls."""

import numpy as np

from controllers.rbfnn import AdaptiveRBFNN
from sim.config import ALPHA_MAX, U_MAX, U_MIN, nominal_trim
from sim.gtm import DEG
from sim.run import run
from sim.scenarios import SCENARIOS, make_scenario


def test_starts_with_trim_commands():
    """Poids nuls au départ : la commande est celle du trim."""
    t = nominal_trim()
    assert np.array_equal(AdaptiveRBFNN().step(t.state, t.state), t.controls)


def test_learns_in_the_right_direction():
    """Avion trop haut et trop rapide : le réseau apprend à piquer et à réduire les gaz."""
    t = nominal_trim()
    x = t.state.copy()
    x[1] += 5.0                     # 5 m trop haut
    x[2] += 1.0                     # 1 m/s trop vite
    ctrl = AdaptiveRBFNN()
    for _ in range(20):
        u = ctrl.step(x, t.state)
    assert u[0] > t.controls[0] and u[1] < t.controls[1]


def test_rejects_gust_without_offset():
    log = run(AdaptiveRBFNN(), make_scenario("gust"))
    assert not log["diverged"]
    assert abs(log["x"][-1, 1] - log["x_ref"][1]) < 0.1 and abs(log["V"][-1] - log["V"][0]) < 0.2
    assert np.all(log["u"] >= U_MIN - 1e-9) and np.all(log["u"] <= U_MAX + 1e-9)


def test_stable_and_in_flight_domain_on_all_scenarios():
    for name in SCENARIOS:
        log = run(AdaptiveRBFNN(), make_scenario(name))
        assert not log["diverged"], name
        assert np.max(log["alpha"]) < ALPHA_MAX + 0.5 * DEG, name
