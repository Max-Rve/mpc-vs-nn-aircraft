function [m, cg, Iyy] = Masse_centrage(x, AVION)
% Masse variable : le carburant brûlé x(10) allège l'avion et déplace le centre de gravité
% (réservoir arrière vidé en premier). cg = [x; z] en m, Iyy en kg.m^2.
[m, cg, Iyy] = gtm_masse(x(10), AVION);
