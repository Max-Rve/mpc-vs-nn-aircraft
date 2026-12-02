# Comparing Model Predictive Control (MPC) and a Neural Network Controller for Autonomous Aircraft Flight Control

PMI – Sujet 60

## Abstract
This project compares three control laws for the longitudinal dynamics of a simulated aircraft. The first is a Model Predictive Controller (MPC), used as the baseline. The second is a neural network trained offline to imitate the MPC. The third is an adaptive neural network that starts from scratch and learns online. We compare their commands, tracking performance, constraint satisfaction and robustness.

## Scénario étudié
Le drone NASA GTM T-2 (maquette à 5,5 % d'un biréacteur, 26 kg) vole en palier à 800 ft et 75 kt.
Une rafale ou de la turbulence le sort de sa trajectoire. Le correcteur doit le ramener à la même
altitude et à la même vitesse, en agissant sur la profondeur et les gaz.

## Structure
```
sim/gtm/            Simulateur GTM T-2 longitudinal non linéaire (port Python de NASA GTM_DesignSim)
  aircraft/         aérodynamique, moteurs, masse, capteurs, équations du mouvement, trim, linéarisation
  environment/      atmosphère, vent (rafale, turbulence)
  simulation.py     avion non linéaire (RK4) et avion linéarisé, à la période de commande
sim/config.py       point de vol, pas de temps (20 Hz), limites des commandes et du domaine de vol
sim/scenarios.py    scénarios : calm, gust, strong_gust, turbulence, mass_mismatch
sim/run.py          boucle fermée : correcteur -> saturation -> avion
sim/main.py         lance les correcteurs sur un scénario et trace la figure
models/             modèle de prédiction linéarisé au trim, observateur de perturbation (Kalman)
controllers/        boucle ouverte, LQR, MPC
tests/              tests pytest
```

## Interface commune des contrôleurs
```python
u = controller.step(x, x_ref)   # x, x_ref : état GTM (10,), u : [delta_e (rad), gaz (%)]
```
`x = [x, h, u, w, q, theta, delta_e, eta1, eta2, fuel_used]` (SI), voir `sim/gtm/aircraft/dynamics.py`.
Un correcteur définit aussi `reset()`, et éventuellement `notify_applied(u)` (commande réellement appliquée après saturation).

## Installation
```bash
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
```

## Utilisation (depuis la racine du dépôt)
```bash
python -m pytest                                 # tests (environ 50 s)
python -m sim.main                               # boucle ouverte, LQR et MPC sur la rafale -> figures/gust.png
python -m sim.main --scenario strong_gust --controller mpc
```

## Choix techniques
- **Avion** : GTM non linéaire, RK4 avec 4 sous-pas par période de 50 ms, servo de profondeur,
  dynamique des moteurs et consommation de carburant.
- **Modèle de prédiction** : linéarisation au trim, sans la position x ni le carburant (8 états).
  Une perturbation équivalente d = [u_g, w_g] est estimée par un Kalman augmenté, puis une cible
  stationnaire (x_s, u_s) assure le suivi sans erreur statique.
- **MPC** : horizon 40 pas (2 s), coût terminal = solution de Riccati du LQR, contraintes dures sur
  les commandes et leurs variations, contraintes souples sur l'incidence (−5° à 10°) et la vitesse.
  Sans contrainte, il redonne exactement le LQR (test). QP résolu par OSQP, environ 1 à 2 ms par pas.

## Licence du simulateur
`sim/gtm/` est dérivé de NASA GTM_DesignSim (LAR-17625-1), publié sous la NASA Open Source Agreement 1.3
(`sim/gtm/data/LicenseAgreement.pdf`) : Copyright 2009 United States Government as represented by the
Administrator of the National Aeronautics and Space Administration. No copyright is claimed in the United
States under Title 17, U.S. Code. All Other Rights Reserved. Modifications par le PMI IPSA : port Python du
modèle longitudinal (2026-10-11), puis intégration à ce dépôt (imports `sim.gtm`, tables dans `sim/gtm/data/`).

## Règles de travail
- Une branche par fonctionnalité, merge sur `main` via pull request.
- L'interface `step(x, x_ref)` ne change pas sans l'accord de tous.
