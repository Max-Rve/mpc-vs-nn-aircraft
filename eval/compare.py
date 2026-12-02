"""Campagne de comparaison : mêmes scénarios, mêmes graines de test pour tous les correcteurs.

    python -m eval.compare                 (environ 10 min sur 8 processus)
    python -m eval.compare --n-seeds 5     (essai rapide)

Graines de test jamais utilisées à l'entraînement (scenarios.seeds('test', n)).
Sorties dans report/ :
    results.csv          une ligne par (correcteur, scénario, graine)
    summary.csv / .md    moyenne, pire cas, épisodes perdus par (correcteur, scénario)
    compare_config.json  configuration, graines, versions
    figures/compare_<indicateur>.png   boîtes à moustaches par scénario
    figures/timing.png                 temps de calcul par pas
    figures/traces_<scénario>.png      superposition temporelle sur la première graine de test
"""

import argparse
import csv
import json
import platform
from pathlib import Path

import numpy as np

from controllers.imitation import DEFAULT_PATH as IMITATION_PATH
from controllers.rl import DEFAULT_PATH as RL_PATH
from eval.parallel import run_many
from eval.plots import COLORS, plot_logs
from scenarios import TEST_SCENARIOS, seeds

ROOT = Path(__file__).resolve().parents[1]
ALL_CONTROLLERS = ("open_loop", "lqr", "mpc", "imitation", "rl")
SUMMARY_KEYS = ("rmse_h", "max_abs_dh", "rmse_V", "max_abs_dV", "recovery_h", "recovery_V", "alpha_max_deg",
                "alpha_violation_time", "effort", "smoothness", "comp_mean_ms", "comp_p99_ms", "comp_max_ms")


def available_controllers(requested):
    out = []
    for c in requested:
        if c == "imitation" and not IMITATION_PATH.is_file():
            print(f"  (imitation ignoré : {IMITATION_PATH} absent)")
        elif c == "rl" and not RL_PATH.is_file():
            print(f"  (rl ignoré : {RL_PATH} absent)")
        else:
            out.append(c)
    return out


def summarize(rows):
    out = []
    keys = sorted({(r["controller"], r["scenario"]) for r in rows}, key=lambda k: (k[1], ALL_CONTROLLERS.index(k[0])))
    for ctrl, scen in keys:
        rs = [r for r in rows if r["controller"] == ctrl and r["scenario"] == scen]
        ok = [r for r in rs if not r["diverged"]]
        s = {"controller": ctrl, "scenario": scen, "n": len(rs), "lost": len(rs) - len(ok)}
        for k in SUMMARY_KEYS:
            v = np.array([r[k] for r in ok], dtype=float)
            fin = v[np.isfinite(v)]
            s[f"{k}_mean"] = float(np.mean(fin)) if len(fin) else np.nan
            s[f"{k}_worst"] = float(np.max(fin)) if len(fin) else np.nan
            if k.startswith("recovery"):
                s[f"{k}_not_recovered"] = int(np.sum(~np.isfinite(v)))
        out.append(s)
    return out


def write_markdown(summary, path):
    cols = [("lost", "perdus"), ("rmse_h_mean", "RMSE h (m)"), ("max_abs_dh_worst", "|Δh| max pire (m)"),
            ("recovery_h_mean", "retour ±0,5 m (s)"), ("rmse_V_mean", "RMSE V (m/s)"),
            ("alpha_violation_time_mean", "α hors domaine (s)"), ("smoothness_mean", "Σ|Δu|²"),
            ("comp_mean_ms", "calcul moy. (ms)"), ("comp_max_ms_worst", "calcul max (ms)")]
    lines = []
    for scen in dict.fromkeys(s["scenario"] for s in summary):
        lines += [f"\n### {scen}\n", "| correcteur | " + " | ".join(c[1] for c in cols) + " |",
                  "|---" * (len(cols) + 1) + "|"]
        for s in (x for x in summary if x["scenario"] == scen):
            vals = []
            for k, _ in cols:
                key = k if k in s else k.replace("comp_mean_ms", "comp_mean_ms_mean")
                v = s.get(key, np.nan)
                vals.append(f"{v:d}" if isinstance(v, int) else f"{v:.3g}")
            lines.append(f"| {s['controller']} | " + " | ".join(vals) + " |")
    path.write_text("# Résultats de la comparaison\n" + "\n".join(lines) + "\n", encoding="utf-8")


def boxplots(rows, controllers, key, label, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    scens = list(dict.fromkeys(r["scenario"] for r in rows))
    fig, axes = plt.subplots(1, len(scens), figsize=(3.2 * len(scens), 4), sharey=False)
    for ax, scen in zip(np.atleast_1d(axes), scens):
        data = [[r[key] for r in rows if r["scenario"] == scen and r["controller"] == c and not r["diverged"]
                 and np.isfinite(r[key])] for c in controllers]
        bp = ax.boxplot(data, patch_artist=True, showfliers=True)
        for patch, c in zip(bp["boxes"], controllers):
            patch.set_facecolor(COLORS.get(c, "0.8"))
            patch.set_alpha(0.6)
        ax.set_xticks(range(1, len(controllers) + 1), controllers, rotation=45)
        ax.set_title(scen)
        ax.grid(True, alpha=0.3)
    np.atleast_1d(axes)[0].set_ylabel(label)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def timing_plot(rows, controllers, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7, 4))
    for i, c in enumerate(controllers):
        rs = [r for r in rows if r["controller"] == c]
        for j, (k, mk) in enumerate((("comp_mean_ms", "o"), ("comp_p99_ms", "s"), ("comp_max_ms", "^"))):
            v = [r[k] for r in rs]
            ax.scatter(np.full(len(v), i) + (j - 1) * 0.2, v, marker=mk, s=10, color=COLORS.get(c, "k"),
                       label=k.replace("comp_", "").replace("_ms", "") if i == 0 else None)
    ax.axhline(50, color="r", ls=":", label="période de commande (50 ms)")
    ax.set_yscale("log")
    ax.set_xticks(range(len(controllers)), controllers)
    ax.set_ylabel("temps de calcul par pas (ms)")
    ax.grid(True, alpha=0.3, which="both")
    ax.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n-seeds", type=int, default=30)
    ap.add_argument("--controllers", nargs="+", default=list(ALL_CONTROLLERS), choices=ALL_CONTROLLERS)
    ap.add_argument("--scenarios", nargs="+", default=list(TEST_SCENARIOS), choices=TEST_SCENARIOS)
    args = ap.parse_args()

    report = ROOT / "report"
    (report / "figures").mkdir(parents=True, exist_ok=True)
    controllers = available_controllers(args.controllers)
    test_seeds = seeds("test", args.n_seeds)
    rows = []
    for scen in args.scenarios:
        first_logs = []
        for c in controllers:
            ms, logs = run_many(c, scen, test_seeds, keep_logs=True)
            rows += ms
            first_logs.append(logs[0])
            lost = sum(m["diverged"] for m in ms)
            ok = [m for m in ms if not m["diverged"]]
            print(f"{scen:16s} {c:10s} perdus {lost:2d}/{len(ms)}  RMSE h {np.mean([m['rmse_h'] for m in ok]) if ok else np.nan:6.3f} m"
                  f"  |dh| max {np.mean([m['max_abs_dh'] for m in ok]) if ok else np.nan:6.2f} m"
                  f"  calcul {np.mean([m['comp_mean_ms'] for m in ms]):6.3f} ms", flush=True)
        plot_logs(first_logs, report / "figures" / f"traces_{scen}.png")

    with open(report / "results.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    summary = summarize(rows)
    with open(report / "summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0]))
        w.writeheader()
        w.writerows(summary)
    write_markdown(summary, report / "summary.md")

    for key, label in (("rmse_h", "RMSE altitude (m)"), ("max_abs_dh", "|Δh| max (m)"),
                       ("recovery_h", "retour dans ±0,5 m (s)"), ("rmse_V", "RMSE vitesse (m/s)"),
                       ("smoothness", "Σ|Δu|² (commandes normalisées)")):
        boxplots(rows, controllers, key, label, report / "figures" / f"compare_{key}.png")
    timing_plot(rows, controllers, report / "figures" / "timing.png")

    import numpy, scipy  # noqa: E401
    cfg = {"controllers": controllers, "scenarios": args.scenarios, "seeds": test_seeds,
           "python": platform.python_version(), "numpy": numpy.__version__, "scipy": scipy.__version__,
           "platform": platform.platform()}
    (report / "compare_config.json").write_text(json.dumps(cfg, indent=2), encoding="utf-8")
    print(f"Résultats : {report / 'summary.md'}")


if __name__ == "__main__":
    main()
