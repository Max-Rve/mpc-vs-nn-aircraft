# Comparing Model Predictive Control (MPC) and a Neural Network Controller for Autonomous Aircraft Flight Control

PMI – Sujet 60

## Abstract
This project compares three control laws for the longitudinal dynamics of a simulated aircraft. The first is a Model Predictive Controller (MPC), used as the baseline. The second is a neural network trained offline to imitate the MPC. The third is an adaptive neural network that starts from scratch and learns online. We compare their commands, tracking performance, constraint satisfaction and robustness.

## Scénario étudié
Le drone NASA GTM T-2 (maquette à 5,5 % d'un biréacteur, 26 kg) vole en palier à 800 ft et 75 kt.
Une rafale, une ascendance forte ou de la turbulence le sort de sa trajectoire. On mesure comment
chaque correcteur le ramène en palier, à la même altitude et à la même vitesse, en agissant sur
la profondeur et les gaz.

| Correcteur | Principe | Fichier |
|---|---|---|
| `open_loop` | commandes figées au trim (avion non piloté) | `controllers/trim_hold.py` |
| `lqr` | LQR discret + observateur de perturbation (référence simple) | `controllers/lqr.py` |
| `mpc` | MPC linéaire sous contraintes, QP résolu par OSQP | `controllers/mpc.py` |
| `imitation` | réseau entraîné hors ligne à imiter le MPC (DAgger) | `controllers/imitation.py` |
| `rl` | réseau parti de zéro, appris en ligne par interaction (SAC) | `controllers/rl.py` |

## Structure
```
sim/gtm/        Simulateur GTM T-2 longitudinal non linéaire (port Python de NASA GTM_DesignSim)
sim/config.py   Point de vol, pas de temps (20 Hz), limites des commandes et du domaine de vol
sim/main.py     Lance un ou plusieurs correcteurs sur un scénario et trace la figure
models/         Modèle de prédiction linéarisé au trim, filtres de Kalman (perturbation, capteurs),
                réseaux entraînés (*.npz, *.zip)
scenarios/      Scénarios de test, reproductibles à partir d'une graine (graines train/test disjointes)
controllers/    Interface commune, LQR, MPC, réseau par imitation, réseau RL
data/           Données d'imitation du MPC et entraînement DAgger
eval/           Boucle fermée, indicateurs, environnement RL, entraînement SAC, comparaison
report/         Résultats (csv, md) et figures
tests/          Tests pytest
```

## Interface commune des contrôleurs
```python
u = controller.step(x, x_ref)   # x : état GTM (10,), x_ref : état de consigne (10,), u : [delta_e (rad), gaz (%)]
```
`x = [x, h, u, w, q, theta, delta_e, eta1, eta2, fuel_used]` (SI), voir `sim/gtm/aircraft/dynamics.py`.
Un correcteur peut aussi définir `reset()` et `notify_applied(u)` (commande réellement appliquée après saturation).

## Installation
```bash
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
```

## Utilisation (depuis la racine du dépôt)
```bash
python -m pytest                                                     # tests (environ 40 s)
python -m sim.main --controller open_loop lqr mpc --scenario gust     # une simulation + figure
python -m data.train_imitation                                       # réseau par imitation (DAgger)
python -m eval.train_rl                                              # réseau RL (SAC)
python -m eval.compare                                               # campagne complète -> report/
```
Scénarios : `calm`, `gust`, `strong_gust`, `turbulence`, `gust_turbulence`, `mass_mismatch`,
`sensor_noise`, `train_mix` (voir `scenarios/scenarios.py`).

## Choix techniques
- **Plante** : GTM non linéaire, RK4 avec 4 sous-pas par période de 50 ms (écart inférieur à 1e-4 m
  par rapport aux 10 sous-pas de la NASA), consommation de carburant active, servo de profondeur
  et dynamique des moteurs.
- **Modèle de prédiction** : `gtm.linearize` au trim, la position x et le carburant étant retirés
  (8 états). Une perturbation équivalente d = [u_g, w_g] est estimée par un Kalman augmenté
  (cours de LQ/Kalman), puis une cible stationnaire (x_s, u_s) assure le suivi sans erreur statique.
- **MPC** : horizon 40 pas (2 s), coût terminal = solution de Riccati du LQR, contraintes dures sur
  les commandes et leurs variations, contraintes souples sur l'incidence (−5° à 10°) et la vitesse.
  Sans contrainte, il redonne exactement le LQR (test). Temps de calcul d'environ 1 ms par pas.
- **Réseaux** : mêmes entrées pour l'imitation et le RL (`controllers/common.features`), inférence
  en numpy.

## Licence du simulateur
`sim/gtm/` est dérivé de NASA GTM_DesignSim (LAR-17625-1), publié sous la NASA Open Source Agreement 1.3
(`sim/gtm/data/LicenseAgreement.pdf`) : Copyright 2009 United States Government as represented by the
Administrator of the National Aeronautics and Space Administration. No copyright is claimed in the United
States under Title 17, U.S. Code. All Other Rights Reserved. Modifications par le PMI IPSA : port Python du
modèle longitudinal (2026-10-11), puis intégration à ce dépôt (imports `sim.gtm`, tables dans `sim/gtm/data/`).

## Planning (jusqu'au 19 décembre)
| Période | Objectif |
|---|---|
| 19 – 22 nov | Démarrage, état de l'art, équations, interface |
| 23 – 29 nov | Simulateur fini, linéarisation, MPC linéaire, pipeline imitation |
| 30 nov – 6 déc | MPC sur le simulateur, réseau par imitation, réseau adaptatif (linéaire) |
| 7 – 13 déc | Réseau adaptatif sur le simulateur, campagne de comparaison |
| 14 – 19 déc | Rapport, slides, soutenance |

## Règles de travail
- Une branche par fonctionnalité, merge sur `main` via pull request.
- L'interface `step(x, x_ref)` ne change pas sans l'accord de tous.
