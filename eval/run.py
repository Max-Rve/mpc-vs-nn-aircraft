"""Boucle fermée générique : un correcteur, un épisode -> journal de simulation.

Ordre à chaque pas k (20 Hz) :
    mesure (état exact, ou estimé à partir des capteurs bruités) -> controller.step(x, x_ref)
    -> saturation des commandes -> plante non linéaire GTM avec le vent du pas k.
Un correcteur peut définir notify_applied(u) pour connaître la commande réellement appliquée.
"""

import time
from dataclasses import dataclass, field

import numpy as np

from models.estimator import SensorEstimator
from models.prediction import prediction_model
from scenarios import Episode
from sim.config import ALPHA_ABORT, H_ERROR_MAX, SUBSTEPS, clip_controls
from sim.gtm import NonlinearPlant, air_data, measure


@dataclass
class Log:
    controller: str
    scenario: str
    seed: int
    t: np.ndarray               # (n+1,)
    x: np.ndarray               # (n+1, 10) état vrai
    u: np.ndarray               # (n, 2) commande appliquée
    wind: np.ndarray            # (n, 4)
    V: np.ndarray               # (n+1,) vitesse air
    alpha: np.ndarray           # (n+1,) incidence
    comp_time: np.ndarray       # (n,) temps de calcul du correcteur [s]
    x_ref: np.ndarray
    diverged: bool = False
    info: dict = field(default_factory=dict)


def run(controller, episode: Episode, substeps=SUBSTEPS, x_ref=None) -> Log:
    plant = NonlinearPlant(episode.params, episode.trim, episode.dt, substeps, fuel_burn=True)
    x = plant.reset(episode.x0)
    x_ref = episode.trim.state.copy() if x_ref is None else np.asarray(x_ref, dtype=float)
    controller.reset()

    estimator, rng = None, None
    if episode.sensor_noise:
        estimator = SensorEstimator(prediction_model(episode.dt))
        estimator.reset(np.concatenate([estimator.m.reduce(x), np.zeros(2)]))
        rng = np.random.default_rng(episode.seed + 12345)

    n = episode.n_steps
    V0, a0 = air_data(x, episode.wind[0])
    X, U, T_c, V, A = [x.copy()], [], [], [V0], [a0]
    diverged = False
    for k in range(n):
        x_meas = x if estimator is None else estimator.update(measure(x, rng, episode.wind[k]), x)

        t0 = time.perf_counter()
        u = clip_controls(controller.step(x_meas, x_ref))
        T_c.append(time.perf_counter() - t0)
        if hasattr(controller, "notify_applied"):
            controller.notify_applied(u)
        if estimator is not None:
            estimator.predict(u - estimator.m.u_trim)

        x = plant.step(u, episode.wind[k])
        Vk, ak = air_data(x, episode.wind[min(k + 1, n - 1)])
        X.append(x.copy())
        U.append(u)
        V.append(Vk)
        A.append(ak)

        if (not np.all(np.isfinite(x)) or abs(x[1] - x_ref[1]) > H_ERROR_MAX
                or not ALPHA_ABORT[0] < ak < ALPHA_ABORT[1]):
            diverged = True
            break

    m = len(U)
    return Log(getattr(controller, "name", type(controller).__name__), episode.name, episode.seed,
               np.arange(m + 1) * episode.dt, np.array(X), np.array(U).reshape(m, 2), episode.wind[:m],
               np.array(V), np.array(A), np.array(T_c), x_ref, diverged, dict(episode.info))
