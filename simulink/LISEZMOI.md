# Modèle Simulink : GTM T-2 + PID non linéaire + RBFNN

Version Simulink du correcteur `controllers/pid_rbfnn.py`, organisée comme le modèle du projet IN511 de J. Alvarez (`model3D_newton`). Elle calcule exactement la même chose que le Python : les trajectoires coïncident à 10⁻¹² près (voir « Validation »). Testé avec MATLAB R2025b.

## Utilisation

1. Ouvrir MATLAB dans ce dossier `simulink/`.
2. Lancer `main_gtm_pid_rbfnn.m`. En tête du script, on choisit :
   - `scenario` : `'calm'`, `'gust'`, `'strong_gust'`, `'turbulence'` ou `'mass_mismatch'` (les mêmes que `sim/scenarios.py`) ;
   - `correcteur` : `'pid_rbfnn'` (réseaux actifs) ou `'pid'` (PID seul : `bel = 0`) ;
   - `vent_on` : 1 pour appliquer les perturbations, 0 pour les couper ;
   - `graine` : tirage de la turbulence.
3. Pour le tableau des 5 scénarios (PID seul et PID + RBFNN), lancer `compare_scenarios.m`.

On peut aussi ouvrir `gtm_pid_rbfnn.slx` et appuyer sur Run : le modèle lance lui-même `init_gtm_pid_rbfnn.m` (callback InitFcn). Les Scopes de la zone grise affichent alors h, V, α, θ, les commandes et D̂.

## Organisation du schéma

Une couleur par partie, dans l'ordre de haut en bas : la simulation en haut, le correcteur PID au milieu, les réseaux de neurones en bas.

| Partie | Couleur | Contenu |
|---|---|---|
| 1. Simulation | bleu | « Perturbations (vent) », gain `vent_on`, « Simulateur GTM T-2 » |
| 2. Correcteur PID | orange | mesures et erreurs, boucle externe (blocs Gain Kp, Kd, Ki), inversion du modèle, boucle interne d'assiette, mixer |
| 3. Réseaux de neurones RBF | vert | « RBFNN altitude » et « RBFNN vitesse » |
| Consigne, enregistrement | gris | palier du trim, To Workspace, Scopes |

L'avion et le correcteur échangent l'état `x` et les commandes `u` par des étiquettes Goto et From (`[x]`, `[u]`), comme dans le modèle du prof. Le correcteur échantillonne `x` à 20 Hz, comme en Python.

### Correspondance avec le sujet du drone

| Sujet IN511 (drone) | Ce modèle (GTM longitudinal) |
|---|---|
| PID de position x, y, z | PID d'altitude ; PD sur s = ∫(V − V_ref), c'est-à-dire un PI sur la vitesse |
| U = m(p̈_d − K_p e_p − K_d e_v − K_i ξ) + mge₃ − D̂ | F_t = m(a_t + g sin γ) − D̂_V et F_n = (m(a_h + g) − D̂_h − F_t sin γ)/cos γ |
| U → poussée et angles voulus | « Inversion du modèle » : F_n donne l'incidence α_d (tables NASA, bornée à [−5, 10]°), puis θ_d = α_d + γ ; F_t donne les gaz |
| PD d'attitude | PD d'assiette : q̇_d = −K_pθ(θ − θ_d) − K_dθ q |
| Mixer (couples → rotors) | « Mixer » : moment voulu → profondeur (tables de Cm) |
| NNx, NNy, NNz (éq. 9 à 11) | RBFNN altitude (e_h, ḣ) et vitesse (s, e_V) ; 70 gaussiennes chacun |

Dans chaque réseau, on voit les trois équations du sujet :
- φ, éq. (9) ;
- D̂ = Wᵀφ, éq. (10) ;
- la loi d'adaptation W(k+1) = W(k) + bel·α·φ·Δe_v, éq. (11), avec la mémoire des poids (bloc 1/z).

### Perturbations

Le vent vaut [w_x ; w_d ; u_g ; w_g]. Il est tenu constant sur chaque période de 50 ms, comme dans le Python. Il se compose de :
- un vent moyen ;
- une rafale « 1 − cos » (début, durée et amplitude dans `VENT`) ;
- une turbulence de Dryden (MIL-F-8785C, basse altitude, intensité modérée) : bruit blanc filtré par H_u(s) et H_w(s).

Le scénario `mass_mismatch` rend l'avion simulé (`AVION`) 10 % plus lourd que le modèle du correcteur (`MODELE`).

## Fichiers

| Fichier | Rôle |
|---|---|
| `gtm_pid_rbfnn.slx` | Le modèle |
| `main_gtm_pid_rbfnn.m` | Script principal : choix, simulation, tracés, indices |
| `compare_scenarios.m` | 5 scénarios × 2 correcteurs : tableau et `figures/compare_scenarios.png` |
| `init_gtm_pid_rbfnn.m` | Paramètres : avion, trim, scénario, gains, réseaux, vent |
| `gtm/` | Physique du GTM en MATLAB, port de `sim/gtm` : atmosphère, aérodynamique, moteurs, masse, équations, trim de Newton. Appelée par les blocs du simulateur et du correcteur |
| `construction/` | `build_gtm_pid_rbfnn.m` régénère le `.slx` à partir du code des blocs (`construction/blocs/*.m`) |

Les tables aérodynamiques sont lues dans `sim/gtm/data/T2_polynomial_aerodatabase.mat` : il n'y a pas de copie.

Le `.slx` est un fichier binaire. Si vous le modifiez dans Simulink, `construction/` n'est plus à jour : modifiez l'un ou l'autre, pas les deux.

## Validation

Les écarts ci-dessous sont mesurés entre Simulink et Python, sur les 800 pas des 40 s de chaque scénario :

| Vérification | Écart max |
|---|---|
| Dérivées de l'état, 200 états, commandes et vents aléatoires | 6·10⁻¹⁵ (relatif) |
| Trim (Newton contre `scipy.optimize.root`) | 7·10⁻¹³ |
| `calm`, `gust`, `strong_gust`, `mass_mismatch`, avec `pid` et `pid_rbfnn` : état, commandes, D̂ | 2·10⁻¹² |
| `turbulence` avec le vent du Python injecté dans le modèle | 7·10⁻¹³ |

Turbulence générée par Simulink, mesurée sur 20 000 s :
- écarts types : 1,649 m/s pour u_g et 1,534 m/s pour w_g (cibles 1,658 et 1,543) ;
- autocorrélation de u_g à T_u : 0,373 (0,368 attendu).

## Résultats (`compare_scenarios.m`)

| Scénario | max \|Δh\| PID | max \|Δh\| PID + RBFNN | α max (PID + RBFNN) |
|---|---|---|---|
| calm (départ 10 m trop haut) | 10,04 m | 10,04 m | 6,3° |
| gust | 1,22 m | 1,09 m | 8,5° |
| strong_gust | 1,59 m | 1,56 m | 9,9° |
| turbulence (tirage Simulink, graine 0) | 1,91 m | 1,59 m | 8,6° |
| mass_mismatch | 1,64 m | 1,57 m | 9,4° |

## À savoir

- **D̂ n'estime pas vraiment D.** La figure 3 de `main_gtm_pid_rbfnn.m` compare D̂ à la perturbation réelle D, recalculée après simulation (vent et erreur de masse). Avec la loi (11) appliquée à la lettre, dW/dt = αφ ė_v, les poids suivent les variations de e_v. Le réseau agit donc surtout comme un amortissement supplémentaire, pas comme un estimateur de D. Dans la rafale forte, D̂_h culmine à environ 40 N alors que D_h monte à 500 N. Le gain du réseau reste modeste (−10 % d'écart d'altitude dans la rafale).
- **Turbulence.** Le tirage Simulink (`randn` et blocs de bruit blanc) n'est pas celui de numpy : pour une même graine, la turbulence diffère de celle du Python. Les statistiques sont les mêmes.
- **Caches.** Simulink crée `slprj/` et `*.slxc` en compilant les blocs MATLAB Function (ignorés par git). La première simulation prend quelques secondes, les suivantes environ 0,5 s.
