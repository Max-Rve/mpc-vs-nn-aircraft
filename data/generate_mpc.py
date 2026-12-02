"""Jeu de données d'imitation : états visités -> commande du MPC (l'expert).

Épisodes du scénario 'train_mix' (graines d'entraînement uniquement), simulateur non linéaire, état exact.
Mode DAgger : à chaque pas, on applique la commande du réseau (probabilité 1 - beta) ou celle du MPC
(probabilité beta), mais on enregistre toujours la commande que le MPC aurait donnée dans cet état.
Le MPC et le réseau reçoivent tous deux la commande réellement appliquée (notify_applied), donc leurs
observateurs restent cohérents. Les épisodes sont répartis sur plusieurs processus.
"""

import os
from multiprocessing import Pool

import numpy as np

from controllers.imitation import ImitationController
from controllers.mpc import MPC
from scenarios import make_episode
from sim.config import ALPHA_ABORT, H_ERROR_MAX, SUBSTEPS, clip_controls
from sim.gtm import NonlinearPlant, air_data


def rollout(args):
    """Un épisode ; renvoie (caractéristiques, commandes MPC, ids d'épisode, diverge)."""
    scenario, seed, beta, layers = args
    ep = make_episode(scenario, seed)
    expert = MPC()
    learner = ImitationController(layers=layers) if layers is not None else None
    rng = np.random.default_rng(seed + 777)

    plant = NonlinearPlant(ep.params, ep.trim, ep.dt, SUBSTEPS, fuel_burn=True)
    x = plant.reset(ep.x0)
    x_ref = ep.trim.state
    expert.reset()
    if learner is not None:
        learner.reset()

    F, U = [], []
    diverged = False
    for k in range(ep.n_steps):
        u_mpc = clip_controls(expert.step(x, x_ref))
        F.append(expert.last_features)          # entrées vues par le MPC dans cet état
        U.append(u_mpc)
        u_exec = u_mpc
        if learner is not None:
            u_nn = clip_controls(learner.step(x, x_ref))
            if rng.random() >= beta:
                u_exec = u_nn
            learner.notify_applied(u_exec)
        expert.notify_applied(u_exec)

        x = plant.step(u_exec, ep.wind[k])
        _, a = air_data(x, ep.wind[min(k + 1, ep.n_steps - 1)])
        if (not np.all(np.isfinite(x)) or abs(x[1] - x_ref[1]) > H_ERROR_MAX
                or not ALPHA_ABORT[0] < a < ALPHA_ABORT[1]):
            diverged = True
            break
    return np.array(F), np.array(U), seed, diverged


def collect(seeds, beta=1.0, layers=None, scenario="train_mix", processes=None):
    processes = processes or min(8, max(1, (os.cpu_count() or 2) - 2))
    jobs = [(scenario, s, beta, layers) for s in seeds]
    with Pool(processes) as pool:
        results = pool.map(rollout, jobs, chunksize=1)
    F = np.concatenate([r[0] for r in results])
    U = np.concatenate([r[1] for r in results])
    ids = np.concatenate([np.full(len(r[0]), r[2]) for r in results])
    n_div = sum(r[3] for r in results)
    return F, U, ids, n_div
