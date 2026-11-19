# Comparing Model Predictive Control (MPC) and a Neural Network Controller for Autonomous Aircraft Flight Control

PMI – Sujet 60

## Abstract
This project compares three control laws for the longitudinal dynamics of a simulated aircraft. The first is a Model Predictive Controller (MPC), used as the baseline. The second is a neural network trained offline to imitate the MPC. The third is an adaptive neural network that starts from scratch and learns online. We compare their commands, tracking performance, constraint satisfaction and robustness.

## Structure
```
sim/            Simulateur d'avion (dynamique longitudinale)
models/         Trim, linéarisation (A, B)
controllers/    MPC, réseau par imitation, réseau adaptatif
data/           Génération et stockage des datasets
scenarios/      Scénarios de test (changement d'altitude, rafale, masse...)
eval/           Métriques, banc de comparaison, figures
report/         Rapport et figures
```

## Interface commune des contrôleurs
```python
u = controller.step(x, x_ref)   # x : état, x_ref : consigne, u : [delta_e, delta_T]
```

## Installation
```bash
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
```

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
