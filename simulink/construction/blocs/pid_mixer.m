function delta_e = Mixer_moment_profondeur(qdot_d, x, MODELE, PID)
% « Mixer » du GTM : comme le mixer du drone transforme les couples en vitesses de rotors, ce
% bloc transforme l'accélération de tangage voulue en braquage de profondeur.
%   M_req = Iyy qdot_d (moment voulu), puis profondeur telle que
%   M_aero(delta_e) + M_moteurs = M_req, par inversion des tables de Cm (Cm décroît avec delta_e).
[V, alpha] = gtm_air_data(x, zeros(4, 1), MODELE);
[rho, pratio] = gtm_atmosphere(x(2), MODELE);
qbar = 0.5*rho*V^2;
qhat = x(5)*MODELE.cbar/(2*V);
[~, cg, Iyy] = gtm_masse(x(10), MODELE);
bras = MODELE.cp - cg;                         % transport du moment au centre de gravité
M_req = Iyy*qdot_d;

[~, ~, My_e] = gtm_moteurs(x(8:9), qbar, pratio, cg, MODELE);
E = PID.elevator_grid;
nE = numel(E);
Ce = gtm_aero(alpha*ones(nE, 1), qhat*ones(nE, 1), E, MODELE);
My_a = qbar*MODELE.S*(MODELE.cbar*Ce(:, 3) + bras(2)*Ce(:, 1) - bras(1)*Ce(:, 2));
delta_e = interp_np(M_req - My_e, flipud(My_a), flipud(E));
