%% MAIN_GTM_RBFNN  GTM T-2 piloté par des réseaux RBF adaptatifs seuls (modèle Simulink)
% Suite du PID + RBFNN : ici, ni PID ni modèle de l'avion. Chaque commande est donnée par un
% réseau RBF qui part de poids nuls et apprend en vol (controllers/rbfnn.py).
% Le modèle gtm_rbfnn.slx lance init_gtm_rbfnn.m au début de chaque simulation (InitFcn), avec
% les choix ci-dessous.
clear; clc; close all;

%-----------------------------------
%       Choix du scénario
%-----------------------------------
scenario   = 'gust';        % 'calm'          air calme, départ 10 m trop haut et 2 m/s trop vite
                            % 'gust'          rafale verticale de 4 m/s pendant 2 s à t = 5 s
                            % 'strong_gust'   ascendance de 8 m/s pendant 1,5 s
                            % 'turbulence'    turbulence de Dryden modérée
                            % 'mass_mismatch' rafale, avion réel 10 % plus lourd que le modèle
correcteur = 'rbfnn';       % 'rbfnn' : réseaux actifs ; 'open_loop' : commandes du trim (bel = 0)
vent_on    = 1;             % 1 : vent appliqué ; 0 : sans vent (le départ décalé de calm et la
                            %     masse de mass_mismatch restent)
graine     = 0;             % tirage de la turbulence

%-----------------------------------
%       Simulation
%-----------------------------------
mdl = 'gtm_rbfnn';
ici = fileparts(mfilename('fullpath'));
addpath(ici, fullfile(ici, 'gtm'));
load_system(fullfile(ici, [mdl '.slx']));
out = sim(mdl);
diverge = out.t(end) < tsim - DT/2;      % bloc « Arrêt si divergence » (seuils de sim/run.py)

%-----------------------------------
%       Grandeurs à tracer
%-----------------------------------
t = out.t;  X = out.X;  Vent = out.Vent;  DU = out.Delta_u;  Eps = out.Eps;
% Commandes appliquées : le simulateur sature la sortie des réseaux (butées, gaz 0 à 100 %)
u_min = [AVION.elevator_min, AVION.throttle_min];
u_max = [AVION.elevator_max, AVION.throttle_max];
U = min(max(out.U, u_min), u_max);
saturee = any(U ~= out.U, 2);
N = numel(t);
V = zeros(N, 1);  alpha = zeros(N, 1);  alpha_fin = zeros(N, 1);
for k = 1:N
    [V(k), alpha(k)] = gtm_air_data(X(k, :)', Vent(k, :)', AVION);    % vitesse air et incidence vraies
    % Le vent est tenu sur chaque période de 50 ms : alpha saute à chaque pas. On calcule aussi alpha
    % en fin de période (x(k+1) avec le vent k, comme les journaux du Python) et on garde le pire.
    [~, alpha_fin(k)] = gtm_air_data(X(min(k + 1, N), :)', Vent(k, :)', AVION);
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
yline([-5 10], ':k', 'LineWidth', 1);
ylabel('\alpha [deg]'); legend('\alpha (avec le vent)', 'domaine de vol', 'Location', 'best')
subplot(4, 1, 4)
plot(t, X(:, 6)*180/pi, 'LineWidth', lw); grid on
ylabel('\theta [deg]'); xlabel('Temps [s]')

figure(2)
subplot(3, 1, 1)
plot(t, U(:, 1)*180/pi, 'LineWidth', lw); hold on; grid on
yline(RN.u_trim(1)*180/pi, '--r', 'LineWidth', 1);
ylabel('\delta_e [deg]'); title(titre); legend('appliquée', 'trim', 'Location', 'best')
subplot(3, 1, 2)
plot(t, U(:, 2), 'LineWidth', lw); hold on; grid on
yline(RN.u_trim(2), '--r', 'LineWidth', 1);
ylabel('Gaz [%]'); legend('appliqués', 'trim', 'Location', 'best')
subplot(3, 1, 3)
plot(t, Vent(:, 3:4), 'LineWidth', lw); grid on
ylabel('Vent [m/s]'); xlabel('Temps [s]'); legend('u_g', 'w_g (> 0 vers le bas)', 'Location', 'best')

figure(3)
subplot(2, 2, 1)
plot(t, DU(:, 1)*180/pi, 'LineWidth', lw); grid on
ylabel('\Delta\delta_e = W_e^T\phi_e [deg]'); title('Ce que les réseaux ajoutent au trim')
subplot(2, 2, 3)
plot(t, DU(:, 2), 'LineWidth', lw); grid on
ylabel('\Deltagaz = W_t^T\phi_t [%]'); xlabel('Temps [s]')
subplot(2, 2, 2)
plot(t, Eps(:, 1), 'LineWidth', lw); grid on
ylabel('\epsilon_e'); title('Erreurs d''apprentissage')
subplot(2, 2, 4)
plot(t, Eps(:, 2), 'LineWidth', lw); grid on
ylabel('\epsilon_t'); xlabel('Temps [s]')
sgtitle(titre)

%-----------------------------------
%       Indices de performance
%-----------------------------------
fprintf('\nScénario %s, correcteur %s (bel = %d), vent_on = %d\n', scenario, correcteur, RN.bel, vent_on);
if diverge
    fprintf('  DIVERGENCE : simulation arrêtée à t = %.2f s (seuils de sim/run.py)\n', t(end));
end
fprintf('  max |h - h_ref| = %6.3f m      max |V air - V_ref| = %6.3f m/s\n', max(abs(e_h)), max(abs(e_V)));
fprintf('  RMS  h - h_ref  = %6.3f m      alpha max = %5.2f deg (domaine : 10 deg)\n', rms(e_h), alpha_max*180/pi);
fprintf('  erreur finale : h %.4f m, V %.4f m/s\n', e_h(end), e_V(end));
fprintf('  commandes saturées sur %.1f %% des pas\n', 100*mean(saturee));
