function [m, cg, Iyy] = gtm_masse(fuel_used, P)
%GTM_MASSE Masse [kg], centre de gravité [x; z] [m] et inertie Iyy [kg.m^2] après avoir brûlé
%   fuel_used [kg]. Le réservoir arrière se vide en premier, ce qui avance le centre de gravité.
%   Port de sim/gtm/aircraft/mass.py ('A/C parameters' de gtm_design.slx).
used = min(max(fuel_used, 0), P.fuel_capacity);
m = P.mass0 - used;
from_aft = min(P.fuel_aft, used);
from_fwd = max(0, used - P.fuel_aft);
cg = (P.mass0*P.cg0 - from_aft*P.pos_aft - from_fwd*P.pos_fwd)/m;
Iyy = P.Iyy0 + P.SLUG_FT2*polyval(P.Iyy_fuel_coefs, used/P.LB);
end
