"""Vérifications du simulateur, des scénarios et du modèle de prédiction."""

import numpy as np

from controllers.trim_hold import TrimHold
from eval.run import run
from models.prediction import prediction_model
from scenarios import SCENARIOS, make_episode, nominal_trim, seeds
from sim.config import DT, SUBSTEPS
from sim.gtm import GTM, NonlinearPlant, derivatives, linearize, rigid_body_modes


def test_trim_is_equilibrium():
    t = nominal_trim()
    f = derivatives(t.state, t.controls, np.zeros(4), GTM, fuel_burn=False)
    assert np.max(np.abs(f[2:9])) < 1e-8          # u, w, q, theta, servo, moteurs à l'équilibre
    assert abs(f[1]) < 1e-8                         # palier : dh/dt = 0


def test_level_flight_in_calm_air():
    t = nominal_trim()
    plant = NonlinearPlant(GTM, t, DT, SUBSTEPS, fuel_burn=False)
    plant.reset()
    for _ in range(int(60 / DT)):
        x = plant.step(t.controls)
    assert abs(x[1] - t.state[1]) < 0.1             # dérive d'altitude < 10 cm en 60 s


def test_rigid_body_modes():
    modes = rigid_body_modes(linearize(GTM, nominal_trim(), DT))
    f_sp, z_sp = modes["short_period"]
    f_ph, z_ph = modes["phugoid"]
    assert f_sp > 10 * f_ph                         # séparation des échelles de temps
    assert 0.0 < z_ph < z_sp < 1.0


def test_linear_model_matches_nonlinear_for_small_inputs():
    """Réponse à une petite impulsion de profondeur : linéaire ≈ non linéaire."""
    t, m = nominal_trim(), prediction_model()
    plant = NonlinearPlant(GTM, t, DT, SUBSTEPS, fuel_burn=False)
    x = plant.reset()
    xb = np.zeros(8)
    for k in range(100):
        du = np.array([np.radians(0.5), 0.0]) if k < 10 else np.zeros(2)
        x = plant.step(t.controls + du)
        xb = m.Ad @ xb + m.Bd @ du + m.cd
    err = np.abs(m.reduce(x) - xb)
    assert err[0] < 0.05 and err[3] < 1e-3          # h à 5 cm près, q à 1e-3 rad/s près


def test_scenarios_are_reproducible_and_seeds_disjoint():
    for name in SCENARIOS:
        a, b = make_episode(name, 7), make_episode(name, 7)
        assert np.array_equal(a.wind, b.wind) and np.array_equal(a.x0, b.x0)
    assert not set(seeds("train", 100)) & set(seeds("test", 100))


def test_open_loop_run():
    log = run(TrimHold(), make_episode("gust", seeds("test", 1)[0]))
    assert not log.diverged and len(log.u) == log.x.shape[0] - 1
