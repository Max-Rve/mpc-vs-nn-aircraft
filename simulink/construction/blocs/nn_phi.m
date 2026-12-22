function phi = Gaussiennes(e_p, e_v, NN_X)
% Fonctions d'activation du réseau RBF, éq. (9) du sujet :
%   phi_j = exp(-(|e_p - mu1_j|^2 + |e_v - mu2_j|^2) / sigma^2),   j = 1..70 (grille 7 x 10)
% Seule adaptation : e_p et e_v sont divisés par la plage de leurs centres (r_p, r_v), car ils
% n'ont pas la même unité. Les centres mu1, mu2 sont donc dans [-1, 1].
phi = exp(-((e_p/NN_X.r_p - NN_X.mu1).^2 + (e_v/NN_X.r_v - NN_X.mu2).^2)/NN_X.sigma^2);
