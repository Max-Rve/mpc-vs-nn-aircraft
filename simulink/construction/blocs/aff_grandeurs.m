function [h, V, alpha_deg, theta_deg, delta_e_deg, gaz] = Grandeurs_a_afficher(x, vent, u, AVION)
% Grandeurs lisibles pour les Scopes : altitude [m], vitesse air [m/s], incidence vraie (avec
% le vent) et assiette [deg], profondeur commandée [deg] et gaz [%].
[V, alpha] = gtm_air_data(x, vent, AVION);
h = x(2);
alpha_deg = alpha*180/pi;
theta_deg = x(6)*180/pi;
delta_e_deg = u(1)*180/pi;
gaz = u(2);
