%% MAIN_GTM_PID_RBFNN  GTM T-2 piloté par le PID non linéaire + réseaux RBF (modèle Simulink)
% Équivalent du mainRotorcraft du projet IN511, adapté au GTM longitudinal.
% Le modèle gtm_pid_rbfnn.slx lance init_gtm_pid_rbfnn.m au début de chaque simulation (InitFcn),
% avec les choix ci-dessous.
clear; clc; close all;

%-----------------------------------
%       Choix du scénario
%-----------------------------------
scenario   = 'gust';        % 'calm'          air calme, départ 10 m trop haut et 2 m/s trop vite
                            % 'gust'          rafale verticale de 4 m/s pendant 2 s à t = 5 s
                            % 'strong_gust'   ascendance de 8 m/s pendant 1,5 s
                            % 'turbulence'    turbulence de Dryden modérée
                            % 'mass_mismatch' rafale, avion réel 10 % plus lourd que le modèle
correcteur = 'pid_rbfnn';   % 'pid_rbfnn' : PID + réseaux RBF ; 'pid' : PID seul (bel = 0)
vent_on    = 1;             % 1 : vent appliqué ; 0 : sans vent (le départ décalé de calm et la
                            %     masse de mass_mismatch restent)
graine     = 0;             % tirage de la turbulence

%-----------------------------------
%       Simulation
%-----------------------------------
mdl = 'gtm_pid_rbfnn';
ici = fileparts(mfilename('fullpath'));
addpath(ici, fullfile(ici, 'gtm'));
load_system(fullfile(ici, [mdl '.slx']));
out = sim(mdl);
diverge = out.t(end) < tsim - DT/2;      % bloc « Arrêt si divergence » (seuils de sim/run.py)

%-----------------------------------
%       Grandeurs à tracer
%-----------------------------------
t = out.t;  X = out.X;  Vent = out.Vent;  D_hat = out.D_hat;  Cons = out.Consignes;
% Commandes appliquées : le simulateur sature la sortie du correcteur (butées, gaz 0 à 100 %)
u_min = [AVION.elevator_min, AVION.throttle_min];
u_max = [AVION.elevator_max, AVION.throttle_max];
U = min(max(out.U, u_min), u_max);
saturee = any(U ~= out.U, 2);
N = numel(t);
V = zeros(N, 1);  alpha = zeros(N, 1);  alpha_fin = zeros(N, 1);  alpha_cor = zeros(N, 1);  D = zeros(N, 2);
for k = 1:N
    x = X(k, :)';
    [V(k), alpha(k)] = gtm_air_data(x, Vent(k, :)', AVION);    % vitesse air et incidence vraies
    [~, alpha_cor(k)] = gtm_air_data(x, zeros(4, 1), MODELE);   % incidence vue du correcteur (sans vent)
    % Le vent est tenu sur chaque période de 50 ms : alpha saute à chaque pas. On calcule aussi alpha
    % en fin de période (x(k+1) avec le vent k, comme les journaux du Python) et on garde le pire.
    [~, alpha_fin(k)] = gtm_air_data(X(min(k + 1, N), :)', Vent(k, :)', AVION);
    % Perturbation réelle D, dans les axes du correcteur : écart d'accélération entre l'avion réel
    % (vent, masse réelle) et le modèle du correcteur (air calme), multiplié par la masse du modèle
    a_reel = gtm_derivees(x, U(k, :)', Vent(k, :)', AVION);
    a_modele = gtm_derivees(x, U(k, :)', zeros(4, 1), MODELE);
    du = a_reel(3) - a_modele(3);  dw = a_reel(4) - a_modele(4);
    m = gtm_masse(x(10), MODELE);
    D(k, :) = m*[du*sin(x(6)) - dw*cos(x(6)), (x(3)*du + x(4)*dw)/hypot(x(3), x(4))];
end
alpha_max = max([alpha; alpha_fin]);
e_h = X(:, 2) - X_ref(2);
e_V = V - TRIM.airspeed;        % vitesse air vraie (avec le vent) ; le correcteur voit V sans le vent
lw = 1.5;
titre = sprintf('Scénario %s, correcteur %s', strrep(scenario, '_', '\_'), strrep(correcteur, '_', '\_'));
if diverge, titre = sprintf('%s (divergence : arrêt à t = %.2f s)', titre, t(end)); end

figure(1)
subplot(4, 1, 1)
plot(t, e_h, 'LineWidth', lw); grid on
ylabel('h - h_{ref} [m]'); title(titre)
subplot(4, 1, 2)
plot(t, e_V, 'LineWidth', lw); grid on
ylabel('V_{air} - V_{ref} [m/s]')
subplot(4, 1, 3)
plot(t, alpha*180/pi, 'LineWidth', lw); hold on; grid on
plot(t, alpha_cor*180/pi, 'LineWidth', 1);
plot(t, Cons(:, 1)*180/pi, '--r', 'LineWidth', 1);
yline([-5 10], ':k', 'LineWidth', 1);
ylabel('\alpha [deg]'); legend('\alpha vraie (avec le vent)', '\alpha sans le vent (vue du correcteur)', ...
                               '\alpha_d (consigne, sans le vent)', 'domaine de vol', 'Location', 'northeast')
subplot(4, 1, 4)
plot(t, X(:, 6)*180/pi, 'LineWidth', lw); hold on; grid on
plot(t, Cons(:, 2)*180/pi, '--r', 'LineWidth', 1);
ylabel('\theta [deg]'); xlabel('Temps [s]'); legend('\theta', '\theta_d (boucle interne)', 'Location', 'best')

figure(2)
subplot(3, 1, 1)
plot(t, U(:, 1)*180/pi, 'LineWidth', lw); grid on
ylabel('\delta_e appliquée [deg]'); title(titre)
subplot(3, 1, 2)
plot(t, U(:, 2), 'LineWidth', lw); grid on
ylabel('Gaz appliqués [%]')
subplot(3, 1, 3)
plot(t, Vent(:, 3:4), 'LineWidth', lw); grid on
ylabel('Vent [m/s]'); xlabel('Temps [s]'); legend('u_g', 'w_g (> 0 vers le bas)', 'Location', 'best')

figure(3)
noms = {'altitude', 'vitesse'};
axes_nn = 'hV';
for j = 1:2
    subplot(2, 1, j)
    plot(t, D_hat(:, j), 'LineWidth', lw); hold on; grid on
    plot(t, D(:, j), '--r', 'LineWidth', 1);
    ylabel(sprintf('D_%s [N]', axes_nn(j)));
    legend(sprintf('D̂ (RBFNN %s)', noms{j}), 'D réelle (vent, masse)', 'Location', 'best')
end
xlabel('Temps [s]'); subplot(2, 1, 1); title(['D̂ (réseaux) et perturbation réelle D, ' titre])

%-----------------------------------
%       Indices de performance
%-----------------------------------
fprintf('\nScénario %s, correcteur %s (bel = %d), vent_on = %d\n', scenario, correcteur, NN.bel, vent_on);
if diverge
    fprintf('  DIVERGENCE : simulation arrêtée à t = %.2f s (seuils de sim/run.py)\n', t(end));
end
fprintf('  max |h - h_ref| = %6.3f m      max |V air - V_ref| = %6.3f m/s\n', max(abs(e_h)), max(abs(e_V)));
fprintf('  RMS  h - h_ref  = %6.3f m      alpha max = %5.2f deg (domaine : 10 deg)\n', rms(e_h), alpha_max*180/pi);
fprintf('  erreur finale : h %.4f m, V %.4f m/s\n', e_h(end), e_V(end));
fprintf('  commandes saturées sur %.1f %% des pas\n', 100*mean(saturee));
