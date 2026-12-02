"""Entraînement du réseau « en ligne » par renforcement : SAC (stable-baselines3), parti de zéro.

    python -m eval.train_rl                    (environ 30 à 60 min sur CPU)

L'agent apprend uniquement en interagissant avec le simulateur (récompense de eval/env.py) : il ne
voit jamais le MPC. Programme progressif : air calme -> rafales -> scénario complet.
Toutes les EVAL_EVERY interactions, l'acteur est évalué en boucle fermée sur des épisodes de
validation fixes (plage 'train', jamais utilisés en test) ; le meilleur est conservé.

Sorties :
    models/rl_policy.npz              acteur retenu (inférence numpy, controllers/rl.py)
    models/rl_sac.zip                 modèle SAC complet (stable-baselines3) en fin d'entraînement
    report/rl_learning_curve.csv      validation en boucle fermée au fil des interactions
    report/rl_monitor.monitor.csv     récompense de chaque épisode d'entraînement
    report/figures/rl_learning_curve.png
"""

import csv
import time
from pathlib import Path

import numpy as np
import torch
from stable_baselines3 import SAC
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor

from controllers.rl import DEFAULT_PATH, NumpyActor
from eval.env import RL_VAL_SEED_OFFSET, GustRejectionEnv
from eval.parallel import run_many

ROOT = Path(__file__).resolve().parents[1]
CONFIG = {
    "total_timesteps": 400_000,
    "n_envs": 8,
    "stage_starts": (0, 60_000, 160_000),   # interactions au début des étapes 0, 1, 2
    "net_arch": [128, 128],
    "gamma": 0.995,
    "learning_rate": 3e-4,
    "batch_size": 256,
    "buffer_size": 400_000,
    "learning_starts": 10_000,
    "gradient_steps": 2,
    "eval_every": 25_000,
    "n_eval": 14,
    "seed": 0,
}


def make_env(i):
    def _f():
        return GustRejectionEnv(stage=0, seed=CONFIG["seed"] * 1000 + i)
    return _f


def summarize(ms):
    ok = [m for m in ms if not m["diverged"]]
    return {
        "diverged": sum(m["diverged"] for m in ms),
        "rmse_h": float(np.mean([m["rmse_h"] for m in ok])) if ok else np.nan,
        "rmse_V": float(np.mean([m["rmse_V"] for m in ok])) if ok else np.nan,
        "max_abs_dh": float(np.mean([m["max_abs_dh"] for m in ok])) if ok else np.nan,
    }


class CurriculumAndEval(BaseCallback):

    def __init__(self, t0):
        super().__init__()
        self.t0, self.stage, self.rows = t0, 0, []
        self.best = (np.inf, np.inf)
        self.next_eval = CONFIG["eval_every"]

    def _on_step(self):
        n = self.num_timesteps
        stage = sum(n >= s for s in CONFIG["stage_starts"]) - 1
        if stage != self.stage:
            self.stage = stage
            self.training_env.env_method("set_stage", stage)
            print(f"  -> étape {stage} du programme à {n} interactions")
        if n >= self.next_eval:
            self.next_eval += CONFIG["eval_every"]
            self.evaluate(n)
        return True

    def evaluate(self, n):
        layers = NumpyActor.from_sb3(self.model).layers
        seeds = [RL_VAL_SEED_OFFSET + i for i in range(CONFIG["n_eval"])]
        s = summarize(run_many("rl", "train_mix", seeds, kwargs={"layers": layers}))
        row = {"timesteps": n, "stage": self.stage, "minutes": (time.time() - self.t0) / 60, **s}
        self.rows.append(row)
        key = (s["diverged"], s["rmse_h"] if np.isfinite(s["rmse_h"]) else np.inf)
        best = key < self.best and self.stage == 2
        if best:
            self.best = key
            DEFAULT_PATH.parent.mkdir(parents=True, exist_ok=True)
            NumpyActor(layers).save(DEFAULT_PATH)
        print(f"  [{n:7d}] étape {self.stage} | validation : {s} {'(meilleur, sauvé)' if best else ''} "
              f"| {row['minutes']:.1f} min", flush=True)


def main():
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--timesteps", type=int, default=CONFIG["total_timesteps"])
    ap.add_argument("--eval-every", type=int, default=CONFIG["eval_every"])
    ap.add_argument("--stage-starts", type=int, nargs=3, default=CONFIG["stage_starts"])
    ap.add_argument("--learning-starts", type=int, default=CONFIG["learning_starts"])
    args = ap.parse_args()
    CONFIG.update(total_timesteps=args.timesteps, eval_every=args.eval_every,
                  stage_starts=tuple(args.stage_starts), learning_starts=args.learning_starts)
    t0 = time.time()
    torch.set_num_threads(4)
    report = ROOT / "report"
    (report / "figures").mkdir(parents=True, exist_ok=True)
    env = VecMonitor(SubprocVecEnv([make_env(i) for i in range(CONFIG["n_envs"])]),
                     filename=str(report / "rl_monitor"))
    model = SAC("MlpPolicy", env, learning_rate=CONFIG["learning_rate"], buffer_size=CONFIG["buffer_size"],
                learning_starts=CONFIG["learning_starts"], batch_size=CONFIG["batch_size"],
                gamma=CONFIG["gamma"], train_freq=1, gradient_steps=CONFIG["gradient_steps"],
                policy_kwargs={"net_arch": CONFIG["net_arch"]}, seed=CONFIG["seed"], verbose=0)
    cb = CurriculumAndEval(t0)
    model.learn(total_timesteps=CONFIG["total_timesteps"], callback=cb)
    cb.evaluate(model.num_timesteps)
    model.save(ROOT / "models" / "rl_sac.zip")
    if not DEFAULT_PATH.is_file():                     # aucun acteur retenu : on garde le dernier
        NumpyActor.from_sb3(model).save(DEFAULT_PATH)
    env.close()

    with open(report / "rl_learning_curve.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(cb.rows[0]))
        w.writeheader()
        w.writerows(cb.rows)
    plot_learning_curve(report)
    print(f"Acteur : {DEFAULT_PATH}  durée {(time.time() - t0) / 60:.1f} min")


def plot_learning_curve(report):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    mon = np.genfromtxt(report / "rl_monitor.monitor.csv", delimiter=",", skip_header=2)
    rows = list(csv.DictReader(open(report / "rl_learning_curve.csv")))
    steps_ep = np.cumsum(mon[:, 1])
    fig, ax = plt.subplots(2, 1, figsize=(8, 7), sharex=True)
    ax[0].plot(steps_ep, mon[:, 0], ".", ms=2, alpha=0.3, color="tab:red")
    k = 50
    if len(mon) > k:
        ax[0].plot(steps_ep[k - 1:], np.convolve(mon[:, 0], np.ones(k) / k, "valid"), color="k", label=f"moyenne glissante ({k} épisodes)")
        ax[0].legend()
    ax[0].set_ylabel("récompense par épisode")
    t = [int(r["timesteps"]) for r in rows]
    ax[1].plot(t, [float(r["rmse_h"]) for r in rows], "o-", label="RMSE altitude (m)")
    ax[1].plot(t, [int(r["diverged"]) for r in rows], "s--", label="épisodes perdus / %d" % CONFIG["n_eval"])
    for s in CONFIG["stage_starts"][1:]:
        for a in ax:
            a.axvline(s, color="0.5", ls=":")
    ax[1].set_xlabel("interactions avec le simulateur")
    ax[1].set_ylabel("validation boucle fermée")
    ax[1].legend()
    for a in ax:
        a.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(report / "figures" / "rl_learning_curve.png", dpi=120)


if __name__ == "__main__":
    main()
