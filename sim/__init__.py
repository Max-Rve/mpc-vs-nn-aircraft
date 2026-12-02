"""Simulateur : GTM T-2 longitudinal (package gtm/) et paramètres communs (config.py)."""

import os

# Matrices minuscules : un seul thread BLAS par processus est plus rapide et évite de saturer la
# mémoire quand plusieurs processus simulent en parallèle (hérité par les processus fils).
for _var in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_var, "1")
