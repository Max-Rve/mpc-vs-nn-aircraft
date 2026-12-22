function [F_moteurs, debit] = Moteurs(x, qbar, pratio, cg, AVION)
% Deux moteurs JetCat P70 : état du retard des gaz eta = x(8:9) -> régime -> poussée.
% F_moteurs = [Fx; Fz; My] (la poussée est inclinée de 2 deg : elle crée un moment de tangage),
% debit : carburant consommé [kg/s].
[Fx, Fz, My, debit] = gtm_moteurs(x(8:9), qbar, pratio, cg, AVION);
F_moteurs = [Fx; Fz; My];
