function [Fx, Fz, My, debit, poussee] = gtm_moteurs(eta, qbar, pratio, cg, P)
%GTM_MOTEURS Les deux moteurs JetCat P70 ('Engines' de gtm_design.slx).
%   eta : état du retard des gaz (2 x n, une colonne par cas), qbar pression dynamique [Pa],
%   pratio = p/p0, cg = [x; z] [m]. Sorties (1 x n) : forces Fx, Fz [N] en axes avion, moment
%   de tangage au centre de gravité My [N.m], débit total de carburant [kg/s], poussée d'un
%   moteur [N]. Gaz -> retard du second ordre -> régime [%] -> poussée [lbf] et débit [lb/min].
%   Port de sim/gtm/aircraft/engines.py.
gaz_retarde = P.lag_C*eta;
regime = polyval(P.throttle_coefs, gaz_retarde);              % % de 123 000 tr/min
ram_drag = P.ram_drag_coef*(qbar/(P.LBF/P.FT^2))*(P.S/P.FT^2);
poussee = max(0, polyval(P.thrust_coefs, regime)*pratio - ram_drag)*P.LBF;
debit = 2*polyval(P.fuel_flow_coefs, regime)*P.LB/60;

Fx = zeros(size(poussee));  Fz = zeros(size(poussee));
for k = 1:2
    Fx = Fx + poussee*cos(P.engine_pitch(k))*cos(P.engine_yaw(k));
    Fz = Fz - poussee*sin(P.engine_pitch(k))*cos(P.engine_yaw(k));
end
bras = P.pos_engine - cg;
My = bras(2)*Fx - bras(1)*Fz;
end
