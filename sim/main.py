"""Lance des correcteurs sur un scénario et trace les réponses.

    python -m sim.main                          # tous les correcteurs sur la rafale
    python -m sim.main --scenario strong_gust
Figure : figures/<scénario>.png
"""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from controllers.lqr import LQR
from controllers.mpc import MPC
from controllers.neural import NeuralController
from controllers.trim_hold import TrimHold
from sim.config import ALPHA_MAX, ALPHA_MIN
from sim.gtm import DEG, air_data
from sim.run import run
from sim.scenarios import SCENARIOS, make_scenario

CONTROLLERS = {"open_loop": TrimHold, "lqr": LQR, "mpc": MPC, "mlp": NeuralController}


def plot(logs, title):
    fig, ax = plt.subplots(5, 1, figsize=(9, 11), sharex=True)
    for log in logs:
        label = log["name"] + (" (diverge)" if log["diverged"] else "")
        V_ref, _ = air_data(log["x_ref"], np.zeros(4))
        ax[0].plot(log["t"], log["x"][:, 1] - log["x_ref"][1], label=label)
        ax[1].plot(log["t"], log["V"] - V_ref)
        ax[2].plot(log["t"], log["alpha"] / DEG)
        ax[3].plot(log["t"], log["u"][:, 0] / DEG)
        ax[4].plot(log["t"], log["u"][:, 1])
    ax[2].axhline(ALPHA_MAX / DEG, color="r", ls=":")
    ax[2].axhline(ALPHA_MIN / DEG, color="r", ls=":")
    for a, name in zip(ax, ["Δh (m)", "ΔV air (m/s)", "α (deg)", "profondeur (deg)", "gaz (%)"]):
        a.set_ylabel(name)
        a.grid(True, alpha=0.3)
    ax[0].legend()
    ax[0].set_title(title)
    ax[-1].set_xlabel("t (s)")
    fig.tight_layout()
    return fig


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--controller", nargs="+", default=list(CONTROLLERS), choices=CONTROLLERS)
    ap.add_argument("--scenario", default="gust", choices=SCENARIOS)
    args = ap.parse_args()

    scenario = make_scenario(args.scenario)
    logs = []
    for name in args.controller:
        log = run(CONTROLLERS[name](), scenario)
        logs.append(log)
        dh = log["x"][:, 1] - log["x_ref"][1]
        print(f"{name:10s} |Δh| max = {np.max(np.abs(dh)):6.2f} m   α max = {np.max(log['alpha']) / DEG:5.1f}°"
              f"   calcul = {1000 * np.mean(log['comp_time']):5.2f} ms/pas   diverge = {log['diverged']}")

    Path("figures").mkdir(exist_ok=True)
    path = Path("figures") / f"{args.scenario}.png"
    plot(logs, args.scenario).savefig(path, dpi=120)
    print(f"Figure : {path}")


if __name__ == "__main__":
    main()
