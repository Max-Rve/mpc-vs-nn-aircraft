"""Simulations en parallèle (un épisode par processus) : renvoie les indicateurs, et les journaux si demandé."""

import os
from multiprocessing import Pool

from controllers.registry import make_controller
from eval.metrics import compute_metrics
from eval.run import run
from scenarios import make_episode


def _job(args):
    name, kwargs, scenario, seed, keep_log = args
    log = run(make_controller(name, **kwargs), make_episode(scenario, seed))
    return compute_metrics(log), (log if keep_log else None)


def run_many(name, scenario, seeds, kwargs=None, keep_logs=False, processes=None):
    processes = processes or min(8, max(1, (os.cpu_count() or 2) - 2))
    jobs = [(name, kwargs or {}, scenario, s, keep_logs) for s in seeds]
    with Pool(processes) as pool:
        out = pool.map(_job, jobs, chunksize=1)
    metrics = [m for m, _ in out]
    return (metrics, [lg for _, lg in out]) if keep_logs else metrics
