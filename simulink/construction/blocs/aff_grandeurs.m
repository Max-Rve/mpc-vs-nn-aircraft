function [h, V, alpha_deg, theta_deg, delta_e_deg, gaz] = Grandeurs_a_afficher(x, vent, u, AVION)
% Grandeurs lisibles pour les Scopes : altitude [m], vitesse air [m/s], incidence vraie (avec
% le vent) et assiette [deg], profondeur et gaz appliqués, c'est-à-dire après la saturation du
% simulateur (butées de la profondeur, gaz de 0 à 100 %) [deg, %].
[V, alpha] = gtm_air_data(x, vent, AVION);
u = min(max(u, [AVION.elevator_min; AVION.throttle_min]), [AVION.elevator_max; AVION.throttle_max]);
h = x(2);
alpha_deg = alpha*180/pi;
theta_deg = x(6)*180/pi;
delta_e_deg = u(1)*180/pi;
gaz = u(2);
