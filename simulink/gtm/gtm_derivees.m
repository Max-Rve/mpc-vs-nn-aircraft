function xdot = gtm_derivees(x, u, vent, P, brule)
%GTM_DERIVEES Dérivée de l'état du GTM : enchaîne les mêmes fonctions que les blocs du
%   sous-système « Simulateur GTM T-2 » du modèle Simulink. Sert au calcul du trim et aux
%   scripts d'analyse (par exemple le calcul de la perturbation réelle D).
if nargin < 5
    brule = true;
end
[rho, pratio] = gtm_atmosphere(x(2), P);
[V, alpha] = gtm_air_data(x, vent, P);
[m, cg, Iyy] = gtm_masse(x(10), P);
[F_aero, qbar] = gtm_forces_aero(x, V, alpha, rho, cg, P);
[Fx_t, Fz_t, My_t, debit] = gtm_moteurs(x(8:9), qbar, pratio, cg, P);
xdot = gtm_equations(x, u, F_aero + [Fx_t; Fz_t; My_t], m, Iyy, debit, P, brule);
end
