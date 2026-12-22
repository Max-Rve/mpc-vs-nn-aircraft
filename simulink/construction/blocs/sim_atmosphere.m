function [rho, pratio] = Atmosphere(x, AVION)
% Atmosphère standard 1976 (layer1atm de la NASA) à l'altitude h = x(2).
% rho : masse volumique [kg/m^3] ; pratio = p/p0 (poussée des moteurs).
[rho, pratio] = gtm_atmosphere(x(2), AVION);
