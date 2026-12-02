"""Figures : superposition temporelle de plusieurs journaux de simulation sur le même épisode."""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from sim.config import ALPHA_MAX, ALPHA_MIN  # noqa: E402
from sim.gtm import DEG, air_data  # noqa: E402

COLORS = {"open_loop": "0.6", "lqr": "tab:green", "mpc": "tab:blue", "imitation": "tab:orange", "rl": "tab:red"}


def plot_logs(logs, path=None, title=None):
    fig, ax = plt.subplots(6, 1, figsize=(9, 13), sharex=True)
    for log in logs:
        c = COLORS.get(log.controller)
        V_ref, _ = air_data(log.x_ref, np.zeros(4))
        lab = log.controller + (" (diverge)" if log.diverged else "")
        ax[0].plot(log.t, log.x[:, 1] - log.x_ref[1], color=c, label=lab)
        ax[1].plot(log.t, log.V - V_ref, color=c)
        ax[2].plot(log.t, log.alpha / DEG, color=c)
        ax[3].plot(log.t[:-1], log.u[:, 0] / DEG, color=c)
        ax[4].plot(log.t[:-1], log.u[:, 1], color=c)
    w = logs[0].wind
    t = logs[0].t[:len(w)]
    ax[5].plot(t, w[:, 3], "k", label="w_g (vers le bas > 0)")
    ax[5].plot(t, w[:, 2], "k--", label="u_g")
    ax[2].axhline(ALPHA_MAX / DEG, color="r", ls=":", lw=1)
    ax[2].axhline(ALPHA_MIN / DEG, color="r", ls=":", lw=1)
    labels = ["Δh (m)", "ΔV air (m/s)", "α (deg)", "δe (deg)", "gaz (%)", "rafale (m/s)"]
    for a, lab in zip(ax, labels):
        a.set_ylabel(lab)
        a.grid(True, alpha=0.3)
    ax[0].legend(loc="upper right")
    ax[5].legend(loc="upper right")
    ax[-1].set_xlabel("t (s)")
    ax[0].set_title(title or f"{logs[0].scenario}, graine {logs[0].seed}")
    fig.tight_layout()
    if path:
        fig.savefig(path, dpi=120)
        plt.close(fig)
    return fig
