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
    if max(abs(r)) < 1e-12 || ~all(isfinite(r))
        break
    end
    J = zeros(3);
    for k = 1:3
        dz = zeros(3, 1);  dz(k) = pas(k);
        J(:, k) = (residu(z + dz) - residu(z - dz))/(2*pas(k));
    end
    if ~(rcond(J) > eps)            % jacobienne singulière ou non finie : Newton a échoué
        break
    end
    z = z - J\r;
end
% isfinite : sans lui, un Newton parti en NaN passerait le test (NaN > 1e-8 est faux)
r = residu(z);
if ~all(isfinite(z)) || ~all(isfinite(r)) || max(abs(r)) > 1e-8
    error('gtm_trim:echec', 'Le calcul du trim n''a pas convergé (%.0f kt, %.0f m)', eas_kt, altitude);
end
% Même contrôle que solve_trim : un trim hors des butées n'est pas tenable
if z(2) < P.elevator_min || z(2) > P.elevator_max || z(3) < P.throttle_min || z(3) > P.throttle_max
    error('gtm_trim:hors_limites', ['Trim hors des butées : profondeur %.2f deg, gaz %.1f %% ' ...
          '(%.0f kt, %.0f m)'], z(2)*180/pi, z(3), eas_kt, altitude);
end

T.airspeed = V;
T.alpha = z(1);
T.altitude = altitude;
T.state = etat(z);
T.controls = [z(2); z(3)];
end
