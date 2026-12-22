function [rho, pratio, a] = gtm_atmosphere(h, P)
%GTM_ATMOSPHERE Atmosphère standard 1976, première couche (layer1atm de la NASA).
%   rho [kg/m^3], pratio = p/p0, a vitesse du son [m/s] à l'altitude h [m].
%   Port de sim/gtm/environment/atmosphere.py (calcul en unités US, comme la NASA).
r = 1716.55915670803;  gam = 1.4;  g = 32.17405;
t_sl = 288.15*1.8;  p_sl = 2116.22;  re = 20855531.5;  km = 1000/0.3048;

z = h/P.FT;
h_gp = min(max(re*z/(re + z), 0), 11*km);     % altitude géopotentielle, bornée à 0-11 km
lapse = -6.5*1.8/km;
t = t_sl + lapse*h_gp;
p = p_sl*(t/t_sl)^(-g/r/lapse);
rho = p/(r*t)*P.SLUG/P.FT^3;
pratio = p/p_sl;
a = sqrt(gam*r*t)*P.FT;
end
