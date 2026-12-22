%% COMPARE_SCENARIOS_RBFNN  Réseaux RBF seuls face à la boucle ouverte, sur les 5 scénarios
% Boucle ouverte : commandes du trim, réseaux coupés (bel = 0). Montre ce qu'apportent les réseaux.
% Tableau dans la console, figure enregistrée dans figures/.
clear; clc; close all;
ici = fileparts(mfilename('fullpath'));
addpath(ici, fullfile(ici, 'gtm'));
mdl = 'gtm_rbfnn';
load_system(fullfile(ici, [mdl '.slx']));

scenarios = {'calm', 'gust', 'strong_gust', 'turbulence', 'mass_mismatch'};
correcteurs = {'open_loop', 'rbfnn'};
vent_on = 1;  graine = 0;
% dV : vitesse air vraie (avec le vent) ; alpha max : pire des deux instants de chaque période
% (début et fin, le vent étant tenu 50 ms) ; saturé : part des pas où la commande est saturée
fprintf('\n%-15s %-10s %12s %14s %12s %10s %8s\n', 'scénario', 'correcteur', 'max|dh| [m]', ...
        'max|dV air|', 'alpha max', 'h final', 'saturé');
figure('Position', [100 100 900 900])
for i = 1:numel(scenarios)
    subplot(numel(scenarios), 1, i); hold on; grid on
    for j = 1:numel(correcteurs)
        scenario = scenarios{i};  correcteur = correcteurs{j};
        out = sim(mdl);
        N = numel(out.t);  V = zeros(N, 1);  alpha = zeros(N, 2);
        for k = 1:N
            [V(k), alpha(k, 1)] = gtm_air_data(out.X(k, :)', out.Vent(k, :)', AVION);
            [~, alpha(k, 2)] = gtm_air_data(out.X(min(k + 1, N), :)', out.Vent(k, :)', AVION);
        end
        e_h = out.X(:, 2) - X_ref(2);
        u_min = [AVION.elevator_min, AVION.throttle_min];   % AVION : créé par l'init, au lancement
        u_max = [AVION.elevator_max, AVION.throttle_max];
        saturee = any(out.U < u_min | out.U > u_max, 2);
        fprintf('%-15s %-10s %12.3f %14.3f %8.2f deg %8.4f m %6.1f %%', scenario, correcteur, max(abs(e_h)), ...
                max(abs(V - TRIM.airspeed)), max(alpha(:))*180/pi, e_h(end), 100*mean(saturee));
        if out.t(end) < tsim - DT/2, fprintf('   DIVERGENCE à t = %.2f s', out.t(end)); end
        fprintf('\n');
        plot(out.t, e_h, 'LineWidth', 1.5);
    end
    ylabel('h - h_{ref} [m]');  title(strrep(scenario, '_', '\_'));
    legend('Boucle ouverte (trim)', 'Réseaux RBF', 'Location', 'best');
end
xlabel('Temps [s]');
if ~isfolder(fullfile(ici, 'figures')), mkdir(fullfile(ici, 'figures')); end
saveas(gcf, fullfile(ici, 'figures', 'compare_scenarios_rbfnn.png'));
fprintf('\nFigure : %s\n', fullfile(ici, 'figures', 'compare_scenarios_rbfnn.png'));
