function y = interp_np(x, xp, fp)
%INTERP_NP Interpolation linéaire de x dans (xp, fp), xp croissant : même résultat que
%   numpy.interp, utilisé par le correcteur Python. Hors de [xp(1), xp(end)], la sortie est
%   bornée à fp(1) ou fp(end) (pas d'extrapolation) : c'est ce qui limite l'incidence voulue au
%   domaine de vol et la profondeur et les gaz à leur course.
n = numel(xp);
if x < xp(1)
    y = fp(1);
elseif x >= xp(n)
    y = fp(n);
else
    j = 1;
    for k = 1:n - 1
        if xp(k) <= x
            j = k;
        end
    end
    y = fp(j) + (fp(j + 1) - fp(j))*(x - xp(j))/(xp(j + 1) - xp(j));
end
end
