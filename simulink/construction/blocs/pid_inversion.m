function [alpha_d, theta_d, gaz] = Inversion_du_modele(a_h, a_t, D_h, D_V, x, MODELE, PID)
% Boucle externe, 2e partie : des accélérations voulues aux consignes de l'avion.
% Sujet (drone) : U = m (p''_d - Kp e_p - Kd e_v - Ki xi) + m g e3 - D_hat, puis U -> poussée T
% et angles voulus. Ici (GTM), dans le repère aérodynamique (gamma = pente) :
%   F_t = m (a_t + g sin(gamma)) - D_V                       force voulue le long de la vitesse
%   F_n = (m (a_h + g) - D_h - F_t sin(gamma)) / cos(gamma)  force voulue normale à la vitesse
% puis F_n -> incidence alpha_d (portance des tables NASA), theta_d = alpha_d + gamma, et
% F_t -> gaz (modèle des moteurs en régime établi). D_h et D_V : sorties D̂ des RBFNN, retranchées
% comme dans le sujet. D̂ est une compensation apprise, pas une mesure de D (D̂_h suit surtout h').
h = x(2);  q = x(5);  theta = x(6);  delta_e = x(7);  eta = x(8:9);
[V, alpha] = gtm_air_data(x, zeros(4, 1), MODELE);      % sans connaître le vent
gamma = theta - alpha;
[rho, pratio] = gtm_atmosphere(h, MODELE);
qbar = 0.5*rho*V^2;
qhat = q*MODELE.cbar/(2*V);
[m, cg] = gtm_masse(x(10), MODELE);

% Forces voulues : gravité compensée, perturbation estimée retranchée
F_t = m*(a_t + MODELE.g*sin(gamma)) - D_V;
F_n = (m*(a_h + MODELE.g) - D_h - F_t*sin(gamma))/cos(gamma);

% Incidence qui donne F_n (portance + composante normale de la poussée actuelle), bornée au
% domaine de vol par la grille [-5, 10] deg (comme l'inclinaison maximale du drone)
[Fx_e, Fz_e] = gtm_moteurs(eta, qbar, pratio, cg, MODELE);
A = PID.alpha_grid;
nA = numel(A);
C = gtm_aero(A, qhat*ones(nA, 1), delta_e*ones(nA, 1), MODELE);
X = qbar*MODELE.S*C(:, 1) + Fx_e;
Z = qbar*MODELE.S*C(:, 2) + Fz_e;
normale = X.*sin(A) - Z.*cos(A);
alpha_d = interp_np(F_n, normale, A);
theta_d = alpha_d + gamma;

% Gaz qui donnent F_t à l'incidence voulue (moteurs en régime établi)
Ca = gtm_aero(alpha_d, qhat, delta_e, MODELE);
G = PID.throttle_grid;
nG = numel(G);
eta_ss = [zeros(1, nG); G'/MODELE.lag_C(2)];
[Fx_t, Fz_t] = gtm_moteurs(eta_ss, qbar, pratio, cg, MODELE);
tangente = (qbar*MODELE.S*Ca(1) + Fx_t)*cos(alpha_d) + (qbar*MODELE.S*Ca(2) + Fz_t)*sin(alpha_d);
gaz = interp_np(F_t, tangente, G);
