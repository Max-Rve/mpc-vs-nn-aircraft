function [F, qbar] = gtm_forces_aero(x, V, alpha, rho, cg, P)
%GTM_FORCES_AERO Efforts aérodynamiques F = [Fx; Fz; My] (axes avion, moment au centre de
%   gravité) et pression dynamique qbar [Pa]. Le moment des tables est donné au point 25 % MAC :
%   il est transporté au centre de gravité. Port de derivatives() dans dynamics.py.
qbar = 0.5*rho*V^2;
qhat = x(5)*P.cbar/(2*max(V, P.KNOT));       % NASA : vitesse bornée à 1 kt
C = gtm_aero(alpha, qhat, x(7), P);
Fx = qbar*P.S*C(1);
Fz = qbar*P.S*C(2);
bras = P.cp - cg;
My = qbar*P.S*P.cbar*C(3) + bras(2)*Fx - bras(1)*Fz;
F = [Fx; Fz; My];
end
