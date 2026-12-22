function arret = Divergence(x, vent, X_ref, ARRET, AVION)
% Arrêt de la simulation si l'avion diverge, avec les mêmes seuils que sim/run.py :
% état non fini, écart d'altitude au palier > ARRET.h_max, ou incidence hors de ARRET.alpha.
% Contrôlé à 20 Hz. vent : celui du pas qui vient de s'écouler, comme sim/run.py (l'incidence
% saute quand le vent change). La sortie 1 déclenche le bloc Stop Simulation.
[~, alpha] = gtm_air_data(x, vent, AVION);
arret = double(~all(isfinite(x)) || abs(x(2) - X_ref(2)) > ARRET.h_max ...
               || ~(alpha > ARRET.alpha(1) && alpha < ARRET.alpha(2)));
