"""Entraînement du réseau par imitation du MPC, avec DAgger.

    python -m data.train_imitation            (environ 15 à 25 min sur 16 cœurs)

Itération 0 : épisodes pilotés par le MPC (clonage de comportement).
Itérations 1..K : le réseau pilote (avec probabilité 1 - beta), le MPC étiquette les états visités,
on agrège tout et on réentraîne (DAgger, Ross et al. 2011). Sans cela, le réseau dérive vers des
états que le MPC ne lui a jamais montrés.

Sorties :
    models/imitation.npz                 poids du réseau (inférence numpy, controllers/imitation.py)
    data/imitation_dataset.npz           données agrégées (caractéristiques, commandes MPC, épisode)
    report/imitation_dagger.csv          indicateurs en boucle fermée après chaque itération
    report/figures/imitation_loss.png    pertes d'entraînement et de validation
"""

import csv
import time
from pathlib import Path

import numpy as np
import torch
from torch import nn

from controllers.common import FEATURE_NAMES
from controllers.imitation import DEFAULT_PATH, NumpyMLP
from data.generate_mpc import collect
from eval.parallel import run_many
from scenarios import seeds
from sim.config import U_MAX, U_MIN

ROOT = Path(__file__).resolve().parents[1]
CONFIG = {
    "hidden": (64, 64),
    "episodes_iter0": 210,
    "episodes_per_iter": 112,
    "betas": (0.5, 0.25, 0.1, 0.0),          # une itération DAgger par valeur
    "epochs_iter0": 60,
    "epochs_per_iter": 30,
    "batch": 512,
    "lr": 1e-3,
    "val_fraction": 0.1,                     # épisodes entiers mis de côté pour la perte de validation
    "n_closed_loop_val": 14,                 # épisodes de validation en boucle fermée
    "seed": 0,
}
U_SCALE = np.array([0.05, 20.0])
VAL_SEED_OFFSET = 500_000                    # graines de validation : dans la plage 'train', disjointes


class MLP(nn.Module):
    def __init__(self, n_in, hidden):
        super().__init__()
        layers, prev = [], n_in
        for h in hidden:
            layers += [nn.Linear(prev, h), nn.Tanh()]
            prev = h
        layers.append(nn.Linear(prev, 2))
        self.net = nn.Sequential(*layers)
        self.register_buffer("u_min", torch.tensor(U_MIN, dtype=torch.float32))
        self.register_buffer("u_max", torch.tensor(U_MAX, dtype=torch.float32))

    def forward(self, f):
        z = self.net(f)
        return self.u_min + (self.u_max - self.u_min) * (torch.tanh(z) + 1.0) / 2.0

    def numpy_layers(self):
        lin = [m for m in self.net if isinstance(m, nn.Linear)]
        return [(m.weight.detach().numpy().astype(float), m.bias.detach().numpy().astype(float)) for m in lin]


def train(model, F, U, ids, epochs, history, rng):
    episodes = np.unique(ids)
    val_eps = rng.choice(episodes, max(1, int(CONFIG["val_fraction"] * len(episodes))), replace=False)
    val = np.isin(ids, val_eps)
    scale = torch.tensor(U_SCALE, dtype=torch.float32)
    Ft, Ut = torch.tensor(F, dtype=torch.float32), torch.tensor(U, dtype=torch.float32)
    Ftr, Utr, Fva, Uva = Ft[~val], Ut[~val], Ft[val], Ut[val]
    opt = torch.optim.Adam(model.parameters(), lr=CONFIG["lr"])
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, epochs)
    for _ in range(epochs):
        model.train()
        perm = torch.randperm(len(Ftr))
        tot = 0.0
        for i in range(0, len(perm), CONFIG["batch"]):
            b = perm[i:i + CONFIG["batch"]]
            loss = (((model(Ftr[b]) - Utr[b]) / scale) ** 2).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
            tot += loss.item() * len(b)
        sched.step()
        model.eval()
        with torch.no_grad():
            vl = (((model(Fva) - Uva) / scale) ** 2).mean().item()
        history.append((tot / len(Ftr), vl))
    return history[-1]


def closed_loop(layers, n):
    val_seeds = [VAL_SEED_OFFSET + i for i in range(n)]
    nn_m = run_many("imitation", "train_mix", val_seeds, kwargs={"layers": layers})
    return nn_m


def summarize(ms):
    ok = [m for m in ms if not m["diverged"]]
    return {
        "diverged": sum(m["diverged"] for m in ms),
        "rmse_h": float(np.mean([m["rmse_h"] for m in ok])) if ok else np.nan,
        "rmse_V": float(np.mean([m["rmse_V"] for m in ok])) if ok else np.nan,
        "max_abs_dh": float(np.mean([m["max_abs_dh"] for m in ok])) if ok else np.nan,
    }


def main():
    t0 = time.time()
    torch.manual_seed(CONFIG["seed"])
    torch.set_num_threads(8)
    rng = np.random.default_rng(CONFIG["seed"])
    model = MLP(len(FEATURE_NAMES), CONFIG["hidden"])
    history, rows = [], []

    mpc_ref = summarize(run_many("mpc", "train_mix", [VAL_SEED_OFFSET + i for i in range(CONFIG["n_closed_loop_val"])]))
    print(f"MPC (référence, validation boucle fermée) : {mpc_ref}")

    train_seeds = iter(seeds("train", 10_000))
    F, U, ids, n_div = collect([next(train_seeds) for _ in range(CONFIG["episodes_iter0"])], beta=1.0)
    print(f"[iter 0] {len(F)} échantillons MPC ({n_div} épisodes divergents)  {time.time() - t0:.0f} s")
    tr, va = train(model, F, U, ids, CONFIG["epochs_iter0"], history, rng)
    cl = summarize(closed_loop(model.numpy_layers(), CONFIG["n_closed_loop_val"]))
    rows.append({"iteration": 0, "beta": 1.0, "samples": len(F), "train_loss": tr, "val_loss": va, **cl})
    print(f"[iter 0] perte train {tr:.2e} val {va:.2e} | boucle fermée {cl}  {time.time() - t0:.0f} s")

    for it, beta in enumerate(CONFIG["betas"], start=1):
        Fn, Un, idn, n_div = collect([next(train_seeds) for _ in range(CONFIG["episodes_per_iter"])],
                                     beta=beta, layers=model.numpy_layers())
        F, U, ids = np.concatenate([F, Fn]), np.concatenate([U, Un]), np.concatenate([ids, idn])
        tr, va = train(model, F, U, ids, CONFIG["epochs_per_iter"], history, rng)
        cl = summarize(closed_loop(model.numpy_layers(), CONFIG["n_closed_loop_val"]))
        rows.append({"iteration": it, "beta": beta, "samples": len(F), "train_loss": tr, "val_loss": va,
                     "rollout_diverged": n_div, **cl})
        print(f"[iter {it}] beta {beta}: {len(F)} échantillons ({n_div} épisodes divergents pendant la collecte) "
              f"| perte train {tr:.2e} val {va:.2e} | boucle fermée {cl}  {time.time() - t0:.0f} s")

    # Sauvegardes
    DEFAULT_PATH.parent.mkdir(parents=True, exist_ok=True)
    NumpyMLP(model.numpy_layers()).save(DEFAULT_PATH, feature_names=np.array(FEATURE_NAMES))
    np.savez_compressed(ROOT / "data" / "imitation_dataset.npz", features=F, u_mpc=U, episode=ids)
    report = ROOT / "report"
    (report / "figures").mkdir(parents=True, exist_ok=True)
    keys = sorted({k for r in rows for k in r})
    with open(report / "imitation_dagger.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    h = np.array(history)
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.semilogy(h[:, 0], label="entraînement")
    ax.semilogy(h[:, 1], label="validation (épisodes non vus)")
    ax.set_xlabel("époque (cumulée sur les itérations DAgger)")
    ax.set_ylabel("MSE (commandes normalisées)")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(report / "figures" / "imitation_loss.png", dpi=120)
    print(f"Modèle : {DEFAULT_PATH}  (MPC de référence : {mpc_ref})  durée totale {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
