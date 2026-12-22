function [e_h, h_point, q, e_V] = Mesures(x, x_ref, MODELE)
% Grandeurs vues par le correcteur, convention du sujet : mesure - consigne.
% Le correcteur ne connaît pas le vent : il calcule la vitesse en air calme (vent nul).
%   e_h     = h - h_ref      erreur d'altitude [m]
%   h_point = h'             vitesse verticale [m/s] (consigne h' = 0 : palier)
%   q                        vitesse de tangage [rad/s]
%   e_V     = V - V_ref      erreur de vitesse [m/s]
[V, ~] = gtm_air_data(x, zeros(4, 1), MODELE);
[V_ref, ~] = gtm_air_data(x_ref, zeros(4, 1), MODELE);
e_h = x(2) - x_ref(2);
h_point = x(3)*sin(x(6)) - x(4)*cos(x(6));
q = x(5);
e_V = V - V_ref;
