"""Génère les données avec le MPC (expert), entraîne le MLP, puis applique DAgger.

    python -m training.train_mlp
Sortie : models/mlp_weights.npz. Les épisodes sont tirés au hasard (graine 1) ; les scénarios de test
et le Monte-Carlo de compare.py ne sont pas utilisés ici.
"""

import argparse
import dataclasses

import numpy as np

from controllers.mpc import MPC, limit
from controllers.neural import features
from models.mlp import MLP
from sim.config import DT, SUBSTEPS, clip_controls, nominal_trim
from sim.gtm import GTM, NonlinearPlant, air_data, dryden_turbulence, one_minus_cosine_gust

EPISODE = 15.0                                  # s


def random_case(rng, duration=EPISODE):
    """Perturbation aléatoire : (paramètres avion, état initial, vent)."""
    trim = nominal_trim()
    n = int(round(duration / DT))
    params, x0, wind = GTM, trim.state.copy(), np.zeros((n, 4))
    kind = rng.choice(["offset", "gust", "turbulence"], p=[0.4, 0.4, 0.2])
    if kind == "offset":
        x0[1] += rng.uniform(-60, 60)           # altitude
        x0[2] += rng.uniform(-5, 6)             # vitesse u
        x0[3] += rng.uniform(-1.5, 1.5)         # vitesse w
        x0[4] += rng.uniform(-0.2, 0.2)         # q
        x0[5] += rng.uniform(-0.1, 0.1)         # theta
    elif kind == "gust":
        amp = [rng.uniform(-3, 3), rng.uniform(-10, 7)]
        wind = one_minus_cosine_gust(n, DT, rng.uniform(0.5, 4.0), rng.uniform(0.8, 3.0), amp)
    else:
        wind = dryden_turbulence(n, DT, rng, airspeed=trim.airspeed, altitude=trim.altitude, intensity="moderate")
    if rng.random() < 0.3:                      # erreur de masse
        params = dataclasses.replace(GTM, mass0=rng.uniform(0.9, 1.15) * GTM.mass0)
    return params, x0, wind


def collect(expert, rng, n_episodes, net=None):
    """Couples (z, v du MPC). net=None : le MPC pilote (avec bruit d'exploration) ; sinon DAgger."""
    trim = nominal_trim()
    m = expert.model
    Z, V = [], []
    for _ in range(n_episodes):
        params, x, wind = random_case(rng)
        plant = NonlinearPlant(params, trim, DT, SUBSTEPS)
        x = plant.reset(x)
        expert.reset()                          # fournit l'observateur et la commande précédente
        noisy = net is None and rng.random() < 0.5
        for w in wind:
            x_bar = m.reduce(x)
            obs = expert.observer
            if obs.initialized:
                obs.predict(expert.u_applied_bar)
            d = obs.update(x_bar)
            u_prev = expert.u_applied_bar
            r = expert.reference(x_bar, m.output_deviation(trim.state))
            z, u_s = features(m, x_bar, r, d, u_prev)
            u_expert = expert.solve(x_bar, r, d, u_prev)
            Z.append(z)
            V.append(u_expert - u_s)

            u_bar = u_expert if net is None else limit(u_s + net.predict(z), u_prev, m.u_trim)
            if noisy:
                u_bar = limit(u_bar + rng.normal(0, [0.01, 2.0]), u_prev, m.u_trim)
            u = clip_controls(m.u_trim + u_bar)
            expert.notify_applied(u)
            x = plant.step(u, w)
            _, alpha = air_data(x, w)
            if abs(x[1] - trim.state[1]) > 100 or not -0.26 < alpha < 0.35:
                break
    return np.array(Z), np.array(V)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--episodes", type=int, default=200)
    ap.add_argument("--dagger", type=int, default=3, help="nombre d'itérations DAgger")
    ap.add_argument("--dagger-episodes", type=int, default=40)
    ap.add_argument("--epochs", type=int, default=80)
    args = ap.parse_args()

    rng = np.random.default_rng(1)
    expert = MPC()
    Z, V = collect(expert, rng, args.episodes)
    net = MLP()
    for it in range(args.dagger + 1):
        if it:
            Zn, Vn = collect(expert, rng, args.dagger_episodes, net=net)
            Z, V = np.vstack([Z, Zn]), np.vstack([V, Vn])
        print(f"Itération {it} : {len(Z)} exemples", flush=True)
        net = MLP()
        net.fit(Z, V, epochs=args.epochs, verbose=True)
        net.save()
    rmse = np.sqrt(np.mean((net.predict(Z) - V) ** 2, axis=0))
    print(f"RMSE d'imitation : profondeur {np.degrees(rmse[0]):.3f}°, gaz {rmse[1]:.2f} %  ({net.n_params} paramètres)")


if __name__ == "__main__":
    main()
