function [V, alpha] = gtm_air_data(x, vent, P)
%GTM_AIR_DATA Vitesse air vraie V [m/s] et incidence alpha [rad].
%   x : état GTM (10x1). vent = [w_x; w_d; u_g; w_g] : vent moyen horizontal et vers le bas
%   (réduit près du sol par le cisaillement), rafales en axes avion. Avec vent = 0, on obtient ce
%   que voit le correcteur, qui ne connaît pas le vent.
%   Port de air_data (sim/gtm/aircraft/dynamics.py) et wind_shear_factor (environment/wind.py).
theta = x(6);
cth = cos(theta);  sth = sin(theta);

% Cisaillement NASA : ln(z/0.15)/ln(20/0.15)/1.8, z hauteur au-dessus de la piste en ft (1-1000)
z = min(max((x(2) - P.runway_alt)/P.FT, 1), 1000);
if P.wind_shear
    shear = log(z/0.15)/log(20/0.15)/1.8;
else
    shear = 1;
end

w_x = shear*vent(1);  w_d = shear*vent(2);
u_r = x(3) - (w_x*cth - w_d*sth) - vent(3);
w_r = x(4) - (w_x*sth + w_d*cth) - vent(4);
V = sqrt(u_r^2 + w_r^2);
alpha = atan2(w_r, u_r);
end
