function [e_h, e_hdot, e_V] = Mesures_et_erreurs(x, x_ref, MODELE)
% Erreurs vues par le correcteur, convention du sujet : mesure - consigne.
% Le correcteur ne connaît pas le vent : il calcule la vitesse en air calme (vent nul). Le vent
% fait donc partie de la perturbation D, que les réseaux RBF doivent compenser.
%   e_h    = h - h_ref                       erreur d'altitude [m]
%   e_hdot = h'                              vitesse verticale [m/s] (consigne h' = 0 : palier)
%   e_V    = V - V_ref                       erreur de vitesse [m/s]
[V, ~] = gtm_air_data(x, zeros(4, 1), MODELE);
[V_ref, ~] = gtm_air_data(x_ref, zeros(4, 1), MODELE);
e_h = x(2) - x_ref(2);
e_hdot = x(3)*sin(x(6)) - x(4)*cos(x(6));
e_V = V - V_ref;
