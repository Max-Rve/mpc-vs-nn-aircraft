"""Main pour faire tourner le simulateur complet : un ou plusieurs correcteurs sur un scénario.

    python -m sim.main --controller mpc lqr open_loop --scenario gust --seed 1000000
Figure : report/figures/<scénario>_<graine>.png ; indicateurs affichés dans le terminal.
"""

import argparse
from pathlib import Path

from controllers.registry import CONTROLLERS, make_controller
from eval.metrics import compute_metrics
from eval.plots import plot_logs
from eval.run import run
from scenarios import SCENARIOS, make_episode, seeds


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--controller", nargs="+", default=["mpc"], choices=CONTROLLERS)
    ap.add_argument("--scenario", default="gust", choices=SCENARIOS)
    ap.add_argument("--seed", type=int, default=seeds("test", 1)[0])
    ap.add_argument("--out", default="report/figures")
    args = ap.parse_args()

    episode = make_episode(args.scenario, args.seed)
    print(f"Scénario {args.scenario}, graine {args.seed} : {episode.info}")
    logs = []
    for name in args.controller:
        log = run(make_controller(name), episode)
        logs.append(log)
        m = compute_metrics(log)
        print(f"  {name:10s} diverge={m['diverged']!s:5s} |dh|max={m['max_abs_dh']:6.2f} m  "
              f"RMSE h={m['rmse_h']:5.2f} m  RMSE V={m['rmse_V']:5.2f} m/s  retour h={m['recovery_h']:5.1f} s  "
              f"alpha max={m['alpha_max_deg']:5.1f}°  calcul={m['comp_mean_ms']:5.2f} ms (max {m['comp_max_ms']:.1f})")

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    path = out / f"{args.scenario}_{args.seed}.png"
    plot_logs(logs, path)
    print(f"Figure : {path}")


if __name__ == "__main__":
    main()
