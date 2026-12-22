function T = gtm_trim(P, eas_kt, altitude)
%GTM_TRIM Palier rectiligne en air calme (trim) par la méthode de Newton.
%   Inconnues : incidence, profondeur et gaz ; équations : u' = w' = q' = 0 à la vitesse
%   équivalente eas_kt [kt] et à l'altitude [m] données. Même calcul que solve_trim
%   (sim/gtm/aircraft/dynamics.py), qui utilise scipy.optimize.root.
rho = gtm_atmosphere(altitude, P);
V = eas_kt*P.KNOT/sqrt(rho/P.rho0);                 % vitesse vraie

etat = @(z) [0; altitude; V*cos(z(1)); V*sin(z(1)); 0; z(1); z(2); 0; z(3)/P.lag_C(2); 0];
residu = @(z) subsref(gtm_derivees(etat(z), [z(2); z(3)], zeros(4, 1), P, false), ...
                      struct('type', '()', 'subs', {{3:5}}));

z = [3*pi/180; 0; 40];                               % alpha, delta_e, gaz
pas = [1e-7; 1e-7; 1e-5];
for iter = 1:50
    r = residu(z);
    if max(abs(r)) < 1e-12
        break
    end
    J = zeros(3);
    for k = 1:3
        dz = zeros(3, 1);  dz(k) = pas(k);
        J(:, k) = (residu(z + dz) - residu(z - dz))/(2*pas(k));
    end
    z = z - J\r;
end
if max(abs(residu(z))) > 1e-8
    error('gtm_trim:echec', 'Le calcul du trim n''a pas convergé');
end

T.airspeed = V;
T.alpha = z(1);
T.altitude = altitude;
T.state = etat(z);
T.controls = [z(2); z(3)];
end
