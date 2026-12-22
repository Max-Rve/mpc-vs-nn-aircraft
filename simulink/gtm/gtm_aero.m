function C = gtm_aero(alpha, qhat, delta_e, P)
%GTM_AERO Coefficients [CX CZ Cm] (axes avion, Cm au point 25 % MAC) des tables NASA.
%   alpha, qhat, delta_e : vecteurs de même longueur n (rad, -, rad). C : n x 3.
%   Somme de la décomposition NASA : avion de base + incrément de profondeur (4 segments
%   ensemble) + amortissement en tangage. Interpolation linéaire, extrapolée hors des tables comme
%   les lookups NASA de l'avion non endommagé. Port de sim/gtm/aircraft/aero.py.
n = numel(alpha);
a = alpha(:)*180/pi;
de = delta_e(:)*180/pi;
qh = qhat(:);
C = interp1_lin(P.alpha_base, P.base, a) ...
    + interp2_lin(P.alpha_elev, P.elevator, P.elev, a, de) ...
    - interp2_lin(P.alpha_elev, P.elevator, P.elev, a, zeros(n, 1)) ...
    + interp2_lin(P.alpha_damping, P.qhat, P.damping, a, qh);
end


function y = interp1_lin(grid, table, x)
n = numel(x);
y = zeros(n, 3);
for k = 1:n
    [i, f] = bracket(grid, x(k));
    y(k, :) = table(i, :)*(1 - f) + table(i + 1, :)*f;
end
end


function y = interp2_lin(grid1, grid2, table, x1, x2)
n = numel(x1);
y = zeros(n, 3);
for k = 1:n
    [i, f] = bracket(grid1, x1(k));
    [j, g] = bracket(grid2, x2(k));
    y(k, :) = reshape(table(i, j, :), 1, 3)*(1 - f)*(1 - g) ...
            + reshape(table(i + 1, j, :), 1, 3)*f*(1 - g) ...
            + reshape(table(i, j + 1, :), 1, 3)*(1 - f)*g ...
            + reshape(table(i + 1, j + 1, :), 1, 3)*f*g;
end
end


function [i, f] = bracket(grid, x)
% Intervalle [grid(i), grid(i+1)] et fraction ; la fraction sort de [0, 1] pour extrapoler.
i = sum(grid <= x);
i = min(max(i, 1), numel(grid) - 1);
f = (x - grid(i))/(grid(i + 1) - grid(i));
end
