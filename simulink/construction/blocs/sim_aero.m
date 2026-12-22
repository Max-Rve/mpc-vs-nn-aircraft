function [F_aero, qbar] = Aerodynamique(x, V, alpha, rho, cg, AVION)
% Efforts aérodynamiques F_aero = [Fx; Fz; My] (axes avion, moment au centre de gravité),
% tables de soufflerie NASA en fonction de alpha, q et de la profondeur delta_e = x(7).
% qbar = rho V^2 / 2 : pression dynamique [Pa], utilisée aussi par les moteurs (traînée de captation).
[F_aero, qbar] = gtm_forces_aero(x, V, alpha, rho, cg, AVION);
