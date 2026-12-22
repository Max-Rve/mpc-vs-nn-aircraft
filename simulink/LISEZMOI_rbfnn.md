# Modèle Simulink : GTM T-2 piloté par des réseaux RBF seuls

Version Simulink du correcteur `controllers/rbfnn.py` : deux réseaux RBF adaptatifs donnent directement la profondeur et les gaz, sans PID ni modèle de l'avion. Le schéma est organisé comme le modèle PID + RBFNN de la branche `feat/PID_RBFNN`. Il calcule exactement la même chose que le Python : les trajectoires coïncident à 10⁻¹¹ près (voir « Validation »). Testé avec MATLAB R2025b.

## Utilisation

1. Ouvrir MATLAB dans ce dossier `simulink/`.
2. Lancer `main_gtm_rbfnn.m`. En tête du script, on choisit :
   - `scenario` : `'calm'`, `'gust'`, `'strong_gust'`, `'turbulence'` ou `'mass_mismatch'` (les mêmes que `sim/scenarios.py`) ;
   - `correcteur` : `'rbfnn'` (réseaux actifs) ou `'open_loop'` (réseaux coupés : `bel = 0`, l'avion garde les commandes du trim) ;
   - `vent_on` : 1 pour appliquer le vent, 0 pour le couper (le départ décalé de `calm` et la masse de `mass_mismatch` restent) ;
   - `graine` : tirage de la turbulence (entier positif ou nul).
3. Pour le tableau des 5 scénarios (réseaux et boucle ouverte), lancer `compare_scenarios_rbfnn.m`.

On peut aussi ouvrir `gtm_rbfnn.slx` et appuyer sur Run : le modèle lance lui-même `init_gtm_rbfnn.m` (callback InitFcn). Les Scopes de la zone grise affichent alors h, V, α, θ, les commandes appliquées (après saturation) et ce que les réseaux ajoutent au trim (Δδe en degrés, Δgaz en %). Si `correcteur` vaut encore `'pid'` ou `'pid_rbfnn'` (valeurs du modèle PID + RBFNN), il est remplacé par `'rbfnn'`, avec un avertissement.

## Organisation du schéma

Une couleur par partie, de haut en bas :

| Partie | Couleur | Contenu |
|---|---|---|
| 1. Simulation | bleu | « Perturbations (vent) », gain `vent_on`, « Simulateur GTM T-2 », « Arrêt si divergence » : identique au modèle PID + RBFNN |
| 2. Mesures et erreurs d'apprentissage | violet | mesures (e_h, h', q, e_V), dérivées, gains, erreurs ε_e et ε_t |
| 3. Réseaux de neurones RBF | vert | « Réseau profondeur », « Réseau gaz », intégrale s, commande u = u_trim + Δu |
| Consigne, enregistrement | gris | palier du trim, To Workspace, Scopes |

L'avion et le correcteur échangent l'état `x` et les commandes `u` par des étiquettes Goto et From (`[x]`, `[u]`). Le correcteur échantillonne `x` à 20 Hz, comme en Python.

Comme `sim/run.py`, la simulation s'arrête si l'écart d'altitude dépasse 100 m, si l'incidence sort de ]−15°, 20°[ ou si l'état n'est plus fini. Le contrôle se fait à 20 Hz, avec le vent du pas qui vient de s'écouler, comme en Python : l'arrêt tombe au même pas. `main_gtm_rbfnn.m` et `compare_scenarios_rbfnn.m` signalent alors « DIVERGENCE » et l'instant de l'arrêt.

## Le correcteur

Chaque commande est la commande du trim plus la sortie d'un réseau RBF de 70 gaussiennes (grille 7 × 10) :

u = u_trim + Wᵀφ(z), avec W = 0 au départ.

L'avion part donc avec les commandes du trim, puis les réseaux apprennent en vol la commande qui le ramène au palier. Le correcteur n'utilise pas de modèle de l'avion : il connaît les commandes du trim, le signe de l'effet de chaque commande et des gains réglés en simulation.

| | Réseau profondeur | Réseau gaz |
|---|---|---|
| Entrées z | e_h, h' | s = ∫e_V dt, e_V |
| Plages des centres | ±30 m, ±6 m/s | ±30 m, ±5 m/s |
| Erreur d'apprentissage | ε_e = C_Q q' + K_HDD h'' + q + K_HD h' + K_H e_h | ε_t = −(K_VD V'' + C_V V' + e_V) |

Les poids apprennent par la loi de Lyapunov de la commande adaptative neuronale directe, dW/dt = Γφε, intégrée à 20 Hz. La loi (11) du sujet ne suffit pas sans PID : une fois intégrée, elle ne donne qu'une action dérivée, et rien ne ramène l'avion à son altitude.

Les dérivées q', h'', V' et V'' sont des différences entre deux pas, divisées par DT (blocs Discrete Derivative). Elles sont nulles au premier pas, comme dans le Python. Le terme en h'' amortit l'altitude ; le terme en V'' compense le retard des moteurs.

Les gains (C_Q, K_HDD, K_HD, K_H, K_VD, C_V, G, Γ) sont dans `init_gtm_rbfnn.m`, avec les mêmes valeurs que `controllers/rbfnn.py`.

### Différences avec le modèle PID + RBFNN

| PID + RBFNN | Réseaux seuls |
|---|---|
| Le PID calcule la commande ; les réseaux y ajoutent une compensation D̂, qui n'estime pas vraiment D | Les réseaux donnent directement la commande |
| Loi (11) du sujet : dW/dt = αφ ė_v | Loi de Lyapunov : dW/dt = Γφε |
| Inversion du modèle par les tables NASA | Aucun modèle de l'avion |
| `bel = 0` : PID seul | `bel = 0` : commandes du trim (boucle ouverte) |

## Fichiers

| Fichier | Rôle |
|---|---|
| `gtm_rbfnn.slx` | Le modèle |
| `main_gtm_rbfnn.m` | Script principal : choix, simulation, tracés, indices |
| `compare_scenarios_rbfnn.m` | 5 scénarios × 2 correcteurs : tableau et `figures/compare_scenarios_rbfnn.png` |
| `init_gtm_rbfnn.m` | Paramètres : avion, trim, scénario, vent, gains et réseaux |
| `gtm/` | Physique du GTM en MATLAB, port de `sim/gtm`. Lit les tables NASA de `sim/gtm/data/` sans les copier |
| `construction/` | `build_gtm_rbfnn.m` régénère le `.slx` à partir du code des blocs (`construction/blocs/*.m`) |

Le dossier `gtm/` et les blocs de la simulation (`construction/blocs/sim_*.m`, `vent_rafale.m`, `aff_grandeurs.m`, `nn_phi.m`) sont identiques à ceux de la branche `feat/PID_RBFNN`. Les autres fichiers ont un nom propre à ce modèle, suffixé `rbfnn`. Les deux modèles peuvent donc cohabiter dans le même dossier après la fusion des deux branches.

Le `.slx` est un fichier binaire. Si vous le modifiez dans Simulink, `construction/` n'est plus à jour : modifiez l'un ou l'autre, pas les deux.

## Validation

Les écarts ci-dessous sont mesurés entre Simulink et Python, sur les 800 pas des 40 s de chaque scénario :

| Vérification | Écart max |
|---|---|
| `calm`, `gust`, `strong_gust`, `mass_mismatch`, avec `rbfnn` et `open_loop` : état | 4·10⁻¹² |
| Mêmes cas : commandes (gaz en %) | 1,3·10⁻¹¹ |
| `turbulence` avec le vent du Python injecté dans le modèle : état, commandes | 4·10⁻¹², 9·10⁻¹² |
| Arrêt si divergence, seuil abaissé pour le test (100 m → 15 m, `calm` en boucle ouverte) | même pas d'arrêt que le Python |

La physique (`gtm/`) et le vent sont ceux du modèle PID + RBFNN, déjà validés :
- dérivées de l'état à 6·10⁻¹⁵ près ;
- trim à 7·10⁻¹³ près ;
- écarts types et autocorrélation de la turbulence de Dryden conformes.

## Résultats (`compare_scenarios_rbfnn.m`)

| Scénario | max \|Δh\| boucle ouverte | max \|Δh\| réseaux | α max (réseaux) | Δh final (réseaux) | Pas saturés (réseaux) |
|---|---|---|---|---|---|
| calm (départ 10 m trop haut) | 24,03 m | 10,10 m | 5,55° | 0,001 m | 0 % |
| gust | 6,42 m | 0,81 m | 8,41° | 0,001 m | 0 % |
| strong_gust | 9,09 m | 1,28 m | 9,53° | 0,000 m | 2,9 % |
| turbulence (tirage Simulink, graine 0) | 39,63 m | 1,43 m | 8,10° | 0,07 m | 13,0 % |
| mass_mismatch | 35,58 m | 0,86 m | 9,38° | 0,000 m | 0 % |

En boucle ouverte, l'avion part en phugoïde et ne revient pas au palier. Avec les réseaux, l'écart final est nul et l'incidence reste sous 10°.

α max est le pire des deux instants de chaque période de 50 ms : le début et la fin, car l'incidence saute quand le vent change. Les journaux du Python associent x(k+1) au vent du pas k : ils ne voient que la fin de période, soit jusqu'à 1,1° de moins dans la rafale forte (8,4° au lieu de 9,5°). Pour juger de la limite de 10°, prendre la valeur du tableau.

## À savoir

- **Turbulence.** Le tirage Simulink (`randn` et blocs de bruit blanc) n'est pas celui de numpy : pour une même graine, la turbulence diffère de celle du Python, d'où 1,43 m ici contre 1,06 m en Python. Les statistiques sont les mêmes.
- **Saturation.** La sortie des réseaux n'est pas saturée dans le correcteur ; le simulateur sature les commandes (butées de la profondeur, gaz de 0 à 100 %). Les réseaux ne voient pas cette saturation : ils continuent d'apprendre quand la commande est en butée (pas d'anti-emballement). C'est le cas sur 2,9 % des pas en rafale forte et 13 % en turbulence. `main_gtm_rbfnn.m` trace les commandes appliquées et affiche ce pourcentage.
- **Dérivées sans bruit.** h'' et V'' sont calculées par différences. Les simulations n'ont pas de bruit de mesure ; sur de vraies mesures, il faudrait les filtrer.
- **Trim.** `gtm/gtm_trim.m` s'arrête sur une erreur si Newton ne converge pas ou si le trim sort des butées, comme `solve_trim`. Sans pas amorti, il peut échouer là où `scipy` converge (par exemple à 170 kt) : seul le palier à 75 kt est utilisé ici.
- **Caches.** Simulink crée `slprj/` et `*.slxc` en compilant les blocs MATLAB Function (ignorés par git). La première simulation d'une session MATLAB prend de 5 à 30 s, les suivantes environ 0,5 s.
- **Version de MATLAB.** Le `.slx` est enregistré avec R2025b. Pour une version plus ancienne, relancer `construction/build_gtm_rbfnn.m` dans cette version, ou exporter depuis R2025b avec `Simulink.exportToVersion`.
