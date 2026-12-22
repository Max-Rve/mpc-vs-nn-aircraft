function [V, alpha] = Donnees_air(x, vent, AVION)
% Vitesse air V [m/s] et incidence alpha [rad] : vitesse de l'avion par rapport à l'air, donc
% en tenant compte du vent. C'est ici que le vent entre dans la simulation.
% vent = [w_x; w_d; u_g; w_g] (vent moyen réduit près du sol + rafales en axes avion).
[V, alpha] = gtm_air_data(x, vent, AVION);
