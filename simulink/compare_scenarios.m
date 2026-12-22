%% COMPARE_SCENARIOS  PID seul et PID + RBFNN sur les 5 scénarios (tableau et figure)
% Même rôle que compare_scenarios.m du projet IN511. Figure enregistrée dans figures/.
clear; clc; close all;
ici = fileparts(mfilename('fullpath'));
addpath(ici, fullfile(ici, 'gtm'));
mdl = 'gtm_pid_rbfnn';
load_system(fullfile(ici, [mdl '.slx']));

scenarios = {'calm', 'gust', 'strong_gust', 'turbulence', 'mass_mismatch'};
correcteurs = {'pid', 'pid_rbfnn'};
vent_on = 1;  graine = 0;
fprintf('\n%-15s %-10s %12s %12s %12s %10s\n', 'scénario', 'correcteur', 'max|dh| [m]', 'max|dV| [m/s]', 'alpha max', 'h final');
figure('Position', [100 100 900 900])
for i = 1:numel(scenarios)
    subplot(numel(scenarios), 1, i); hold on; grid on
    for j = 1:numel(correcteurs)
        scenario = scenarios{i};  correcteur = correcteurs{j};
        out = sim(mdl);
        N = numel(out.t);  V = zeros(N, 1);  alpha = zeros(N, 1);
        for k = 1:N
            [V(k), alpha(k)] = gtm_air_data(out.X(k, :)', out.Vent(k, :)', AVION);
        end
        e_h = out.X(:, 2) - X_ref(2);
        fprintf('%-15s %-10s %12.3f %12.3f %10.2f deg %8.4f m\n', scenario, correcteur, max(abs(e_h)), ...
                max(abs(V - TRIM.airspeed)), max(alpha)*180/pi, e_h(end));
        plot(out.t, e_h, 'LineWidth', 1.5);
    end
    ylabel('h - h_{ref} [m]');  title(strrep(scenario, '_', '\_'));
    legend('PID', 'PID + RBFNN', 'Location', 'best');
end
xlabel('Temps [s]');
if ~isfolder(fullfile(ici, 'figures')), mkdir(fullfile(ici, 'figures')); end
saveas(gcf, fullfile(ici, 'figures', 'compare_scenarios.png'));
fprintf('\nFigure : %s\n', fullfile(ici, 'figures', 'compare_scenarios.png'));
