"""Boucle fermée : un correcteur pilote l'avion non linéaire pendant un scénario.

À chaque pas (20 Hz) : état x -> controller.step(x, x_ref) -> saturation -> avion GTM (RK4) -> x suivant.
"""

import time

import numpy as np

from sim.config import ALPHA_ABORT, DT, H_ERROR_MAX, SUBSTEPS, clip_controls, nominal_trim
from sim.gtm import NonlinearPlant, air_data


def run(controller, scenario):
    """Renvoie un dictionnaire de tableaux : t, x, u, V, alpha, wind, comp_time, diverged."""
    trim = nominal_trim()
    plant = NonlinearPlant(scenario.params, trim, DT, SUBSTEPS)
    x = plant.reset(scenario.x0)
    x_ref = trim.state                                  # consigne : revenir au palier du trim
    controller.reset()

    X, U, T_c = [x.copy()], [], []
    diverged = False
    for k, wind in enumerate(scenario.wind):
        t0 = time.perf_counter()
        u = clip_controls(controller.step(x, x_ref))
        T_c.append(time.perf_counter() - t0)
        if hasattr(controller, "notify_applied"):      # le correcteur apprend la commande saturée
            controller.notify_applied(u)

        x = plant.step(u, wind)
        X.append(x.copy())
        U.append(u)

        _, alpha = air_data(x, wind)
        if not np.all(np.isfinite(x)) or abs(x[1] - x_ref[1]) > H_ERROR_MAX \
                or not ALPHA_ABORT[0] < alpha < ALPHA_ABORT[1]:
            diverged = True
            break

    X, U = np.array(X), np.array(U)
    wind = scenario.wind[:len(U)]
    V, alpha = air_data(X[1:], wind)
    return {"name": getattr(controller, "name", type(controller).__name__),
            "t": np.arange(len(U)) * DT, "x": X[1:], "u": U, "V": V, "alpha": alpha,
            "wind": wind, "comp_time": np.array(T_c), "x_ref": x_ref, "diverged": diverged}
