# Carte du simulateur GTM

Trois niveaux, du plus général au plus détaillé :

1. **La boucle de simulation** : qui appelle qui, à chaque pas de 0,05 s.
2. **La physique `f(x, u, vent)`** : ce qui se passe dans `derivatives()`, étape par étape.
3. **Les dépendances entre fichiers** : trim, linéarisation, modèle de prédiction, correcteurs.

Notations : `qbar` = q̄ = ½ρV², `qhat` = q̂ = q·cbar/(2V), `cbar` = corde moyenne c̄. Les angles sont en radians partout dans le code.

---

## Niveau 1 — La boucle de simulation (`sim/run.py : run(controller, scenario)`)

```
 AVANT LA BOUCLE
 ───────────────
  sim/config.py                                   sim/scenarios.py
  ├─ nominal_trim()  ──► trim (x*, u*)  [ch. 6]    make_scenario(name, duration, seed)  [ch. 8]
  ├─ DT = 0.05 s, SUBSTEPS = 4          [ch. 1]    ├─ params : GTMParams (avion « réel », ex. 10 % plus lourd)
  └─ clip_controls(u) : U_MIN..U_MAX    [ch. 4]    ├─ x0     : état initial (10,)
                                                   └─ wind   : historique du vent (n_pas, 4)

  plant = NonlinearPlant(scenario.params, trim, DT, SUBSTEPS)      sim/gtm/simulation.py
  x     = plant.reset(scenario.x0)
  x_ref = trim.state                                               (consigne : revenir au trim)
  controller.reset()

 LA BOUCLE  (40 s / 0,05 s = 800 tours)
 ──────────
  for k, wind in enumerate(scenario.wind):
   │
   │  ① LE PILOTE DÉCIDE                                           controllers/*.py  [ch. 9]
   │     u = controller.step(x, x_ref)              x (10,) ──► u (2,) = [δe_cmd rad, throttle_cmd %]
   │     u = clip_controls(u)                       sim/config.py : butées de commande
   │     controller.notify_applied(u)               (le correcteur apprend la commande vraiment appliquée)
   │
   │  ② LA PHYSIQUE AVANCE DE DT                                    sim/gtm/simulation.py  [ch. 1, 5]
   │     x = plant.step(u, wind)
   │         └─► NonlinearPlant.predict(x, u, wind)
   │               h = DT / SUBSTEPS = 0,0125 s
   │               répéter SUBSTEPS fois :                   (u et wind TENUS constants)
   │                 k1 = derivatives(x,          u, wind) ─┐
   │                 k2 = derivatives(x + h/2 k1, u, wind)  │
   │                 k3 = derivatives(x + h/2 k2, u, wind)  ├──► NIVEAU 2
   │                 k4 = derivatives(x + h   k3, u, wind) ─┘
   │                 x  = x + h/6 (k1 + 2 k2 + 2 k3 + k4)           RK4
   │                 x[6] = clip(δe, -30°, +20°)                   butées gouverne
   │                 x[9] = min(fuel_used, fuel_capacity)
   │
   │  ③ ON ENREGISTRE ET ON SURVEILLE
   │     V, alpha = air_data(x, wind)                               sim/gtm/aircraft/dynamics.py
   │     arrêt (diverged = True) si x non fini, |h - h_ref| > H_ERROR_MAX (100 m)
   │                              ou alpha hors ALPHA_ABORT (-15°, +20°)
   ▼
  log = {name, t, x, u, V, alpha, wind, comp_time, x_ref, diverged}
         └──► sim/main.py : plot(logs)  ──►  figures/<scénario>.png
```

---

## Niveau 2 — La physique (`sim/gtm/aircraft/dynamics.py : derivatives(state, controls, wind, p, fuel_burn)`)

```
 ENTRÉES
 ───────
   state    (10,) = [  x  |  h  |  u  |  w  |  q  |  θ  |  δe  |  η1  |  η2  | fuel_used ]
   indice            0     1     2     3     4     5     6      7      8       9
   unité             m     m    m/s   m/s  rad/s  rad   rad    %·s   %·s²     kg

   controls (2,)  = [ δe_cmd (rad) | throttle_cmd (%) ]
   wind     (4,)  = [ w_x | w_d | u_g | w_g ]   m/s : vent moyen (horizontal, vers le bas) + rafale (axes avion)
   p              = GTM  (GTMParams)            sim/gtm/aircraft/params.py : masse, inerties, S, cbar,
                                                positions (cg0, cp, moteurs, réservoirs), polynômes moteur,
                                                servo, butées         (unités US -> SI : sim/gtm/units.py)

 ┌─ ① ATMOSPHÈRE ──────────────── sim/gtm/environment/atmosphere.py : atmosphere(h) ──────── ch. 3
 │    T = T0 - L·h      p/p0 = (T/T0)^(g/(R·L))      ρ = p / (R·T)      a = √(γ·R·T)
 │    SORTIES : rho, pratio (= p/p0), a
 └─────────────────────────────────────────────────────────────────────────────────────────

 ┌─ ② DONNÉES AIR ─────────────── dynamics.py : air_data(state, wind) ───────────────────── ch. 2, 8
 │    shear = wind_shear_factor(h)                      sim/gtm/environment/wind.py
 │    vitesse de l'avion PAR RAPPORT À L'AIR (on retire le vent) :
 │       u_r = u - shear·(w_x·cosθ - w_d·sinθ) - u_g
 │       w_r = w - shear·(w_x·sinθ + w_d·cosθ) - w_g
 │    V     = √(u_r² + w_r²)            alpha = atan2(w_r, u_r)
 │    qbar  = ½·rho·V²                  qhat  = q·cbar / (2·max(V, 1 kt))
 └─────────────────────────────────────────────────────────────────────────────────────────

 ┌─ ③ MASSE ───────────────────── sim/gtm/aircraft/mass.py : mass_properties(fuel_used, p) ─ ch. 4
 │    m   = mass0 - fuel_used
 │    cg  = (mass0·cg0 - brûlé_arrière·pos_aft - brûlé_avant·pos_fwd) / m    (arrière vidé d'abord)
 │    Iyy = Iyy0 + polyval(Iyy_fuel_coefs, fuel_used en lb)            (effet minuscule)
 │    SORTIES : mass, cg [x, z], Iyy
 └─────────────────────────────────────────────────────────────────────────────────────────

 ┌─ ④ AÉRODYNAMIQUE ───────────── sim/gtm/aircraft/aero.py : aero_coefficients(alpha, qhat, δe) ─ ch. 3
 │    aero_tables()  ◄── sim/gtm/data/T2_polynomial_aerodatabase.mat   (lu une seule fois : lru_cache)
 │       base    (alpha)          32 points        -> [CX, CZ, Cm]
 │       elev    (alpha, δe)      32 × 6 points    -> [CX, CZ, Cm]
 │       damping (alpha, qhat)    24 × 15 points   -> [CX, CZ, Cm]
 │    [CX, CZ, Cm] =  _interp1(base, alpha)                               (linéaire)
 │                  + _interp2(elev, alpha, δe) - _interp2(elev, alpha, 0) (bilinéaire)
 │                  + _interp2(damping, alpha, qhat)
 │    ── retour dans derivatives() ──
 │    Fx_a = qbar·S·CX          Fz_a = qbar·S·CZ                      (déjà dans le repère avion)
 │    r    = p.cp - cg                                                (point 25 % corde -> CG)
 │    My_a = qbar·S·cbar·Cm + r_z·Fx_a - r_x·Fz_a
 └─────────────────────────────────────────────────────────────────────────────────────────

 ┌─ ⑤ MOTEURS ─────────────────── sim/gtm/aircraft/engines.py : engines(eta, qbar, pratio, cg, p) ─ ch. 4
 │    throttle_ret = lag_C · η                                        (sortie du retard moteur)
 │    rpm      = polyval(throttle_coefs, throttle_ret)                % de 123 000 tr/min
 │    ram_drag = ram_drag_coef · qbar · S                             (en lbf)
 │    poussée  = max(0, polyval(thrust_coefs, rpm)·pratio - ram_drag)   par moteur
 │    conso    = 2 · polyval(fuel_flow_coefs, rpm)                    deux moteurs, kg/s
 │    Fx_t = Σ T·cos(calage)·cos(lacet)      Fz_t = -Σ T·sin(calage)·cos(lacet)
 │    r    = p.pos_engine - cg               My_t = r_z·Fx_t - r_x·Fz_t      (moteurs sous le CG : cabreur)
 │    SORTIES : Fx_t, Fz_t, My_t, fuel_flow, thrust
 └─────────────────────────────────────────────────────────────────────────────────────────

 ┌─ ⑥ NEWTON dans le repère avion (qui tourne) ───── dans derivatives() ────────────────── ch. 2
 │    du/dt = (Fx_a + Fx_t)/m - g·sinθ - q·w
 │    dw/dt = (Fz_a + Fz_t)/m + g·cosθ + q·u
 │    dq/dt = (My_a + My_t)/Iyy
 └─────────────────────────────────────────────────────────────────────────────────────────

 ┌─ ⑦ CINÉMATIQUE ─────────────── dans derivatives() ───────────────────────────────────── ch. 2
 │    dx/dt = u·cosθ + w·sinθ          dh/dt = u·sinθ - w·cosθ          dθ/dt = q
 └─────────────────────────────────────────────────────────────────────────────────────────

 ┌─ ⑧ ACTIONNEURS ET CARBURANT ── dans derivatives() ───────────────────────────────────── ch. 4
 │    servo   : rate      = clip(servo_bandwidth·(δe_cmd - δe), ±servo_rate)    5 Hz, 300°/s
 │              dδe/dt    = 0 si δe en butée et rate pousse vers l'extérieur, sinon rate
 │    moteurs : throttle  = clip(throttle_cmd, 0, 100)
 │              dη/dt     = lag_A·η + lag_B·throttle                          retard du 2e ordre
 │    carbu   : dfuel/dt  = fuel_flow   (si fuel_burn et réservoirs non vides, sinon 0)
 └─────────────────────────────────────────────────────────────────────────────────────────

 SORTIE
 ──────
   dx/dt (10,) = [ dx/dt | dh/dt | du/dt | dw/dt | dq/dt | dθ/dt | dδe/dt | dη1/dt | dη2/dt | dfuel/dt ]
                 └── ⑦ ──────┘ └──────── ⑥ ────────┘   ⑦     └────────── ⑧ ──────────────────┘

 ORDRE DES CALCULS : ① et ② avant tout (il faut ρ et V pour qbar) ; ③ avant ④ et ⑤ (il faut le CG pour les
 moments) ; ④ et ⑤ avant ⑥ (il faut les forces). La commande n'entre QUE dans ⑧ : elle agit sur l'avion
 seulement à travers δe et η, qui sont des états.
```

---

## Niveau 3 — Les dépendances entre fichiers

```
 sim/gtm/  ─── LE SIMULATEUR (l'avion « réel ») ──────────────────────────────────────────────────
 │
 ├─ units.py                       FT, LBF, SLUG, LB, KNOT, DEG, G
 ├─ aircraft/params.py             GTMParams, GTM                      ◄── units
 ├─ environment/atmosphere.py      atmosphere(h), RHO0
 ├─ environment/wind.py            wind_shear_factor, one_minus_cosine_gust, dryden_turbulence   [ch. 8]
 ├─ aircraft/aero.py               aero_tables, aero_coefficients      ◄── data/*.mat
 ├─ aircraft/engines.py            engines
 ├─ aircraft/mass.py               mass_properties
 ├─ aircraft/sensors.py            measure, outputs, NOISE_STD          (bruit de mesure, non utilisé par run)
 ├─ aircraft/dynamics.py
 │    ├─ air_data()                ◄── wind_shear_factor
 │    ├─ derivatives()             ◄── atmosphere, air_data, mass_properties, aero_coefficients, engines
 │    ├─ solve_trim()  -> Trim     ◄── derivatives + scipy.optimize.root                        [ch. 6]
 │    ├─ linearize()   -> LinearModel (A, B, E, f0, Ad, Bd, Ed, cd)                             [ch. 7]
 │    │                            ◄── derivatives (différences finies) + scipy cont2discrete (ZOH)
 │    └─ rigid_body_modes()        ◄── valeurs propres de A
 └─ simulation.py
      ├─ NonlinearPlant            reset / step / predict : RK4 sur derivatives                 [ch. 5]
      └─ LinearPlant               reset / step / predict : x[k+1] = Ad x + Bd u + cd           [ch. 7]

 sim/  ─── L'EXPÉRIENCE ──────────────────────────────────────────────────────────────────────────
 ├─ config.py      DT, SUBSTEPS, EAS_KT, ALTITUDE, limites U_MIN/U_MAX/DU_MAX, ALPHA_*, V_*,
 │                 nominal_trim() ◄── solve_trim,   clip_controls()
 ├─ scenarios.py   SCENARIOS, make_scenario() ◄── one_minus_cosine_gust, dryden_turbulence     [ch. 8]
 ├─ run.py         run(controller, scenario) ◄── NonlinearPlant, air_data, config
 └─ main.py        CONTROLLERS, plot(), main()   ◄── run, scenarios      (python -m sim.main)

 models/  ─── CE QUE « PENSE » LE CORRECTEUR ─────────────────────────────────────────────────────
 ├─ prediction.py  prediction_model() -> PredictionModel (8 états : Ad, Bd, Ed, cd, C_V, C_alpha)
 │                 ◄── linearize, nominal_trim                                                 [ch. 7]
 └─ estimator.py   DisturbanceObserver (Kalman augmenté : estime la perturbation d) ◄── prediction [ch. 9]

 controllers/  ─── LES PILOTES (interface : reset(), step(x, x_ref) -> u, notify_applied(u)) ──────
 ├─ trim_hold.py   TrimHold : u = u* (boucle ouverte)
 ├─ common.py      poids W_H, W_V, W_Q, R_U, S_DU ; state_weight() ; steady_state_target() ;
 │                 ModelBasedController  ◄── prediction_model, DisturbanceObserver            [ch. 9]
 └─ lqr.py         lqr_gain() (Riccati discrète), LQR ◄── ModelBasedController
                   (futur : mpc.py, réseau imitant le MPC, réseau adaptatif — même interface step)

 tests/  ─── LES VÉRIFICATIONS ────────────────────────────────────────────────────────────────────
 ├─ test_simulator.py     trim = équilibre, vol en palier, modes, linéaire ≈ non linéaire, scénarios
 └─ test_controllers.py   cible stationnaire = équilibre, LQR sans erreur statique après rafale,
                          LQR stable (rafale, turbulence, erreur de masse)
```
