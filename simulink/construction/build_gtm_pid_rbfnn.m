function build_gtm_pid_rbfnn()
%BUILD_GTM_PID_RBFNN Génère ../gtm_pid_rbfnn.slx : schéma, couleurs, commentaires et code des
%   blocs MATLAB Function (lu dans blocs/*.m).
%   Inutile pour utiliser le modèle. Sert à le recréer à l'identique, et à relire le schéma sous
%   forme de texte (le .slx est un fichier binaire). Si vous modifiez le modèle directement dans
%   Simulink, ce script n'est plus à jour : modifiez l'un ou l'autre, pas les deux.

ici = fileparts(mfilename('fullpath'));
racine = fileparts(ici);
addpath(racine, fullfile(racine, 'gtm'));
B = @(nom) fullfile(ici, 'blocs', nom);

mdl = 'gtm_pid_rbfnn';
fichier = fullfile(racine, [mdl '.slx']);
if bdIsLoaded(mdl), close_system(mdl, 0); end
if isfile(fichier), delete(fichier); end
new_system(mdl);

% Couleurs : une par partie (zone claire, blocs plus foncés)
SIM = struct('zone', '[0.87 0.93 1.00]', 'bloc', '[0.62 0.80 1.00]');
PID = struct('zone', '[1.00 0.93 0.82]', 'bloc', '[1.00 0.76 0.45]');
NN  = struct('zone', '[0.88 0.97 0.87]', 'bloc', '[0.60 0.88 0.58]');
GRIS = struct('zone', '[0.95 0.95 0.95]', 'bloc', '[1 1 1]');

%% ===================== Réglages du modèle =====================
chemin_modele = sprintf(['d_mdl = fileparts(get_param(''%s'', ''FileName''));\n' ...
                         'addpath(d_mdl, fullfile(d_mdl, ''gtm''));\nclear d_mdl\n'], mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'Ts_sim', ...
    'StopTime', 'tsim', 'SaveTime', 'off', 'SaveOutput', 'off', 'SaveState', 'off', ...
    'SignalLogging', 'off', 'ReturnWorkspaceOutputs', 'on', ...
    'PostLoadFcn', chemin_modele, ...
    'InitFcn', [chemin_modele 'init_gtm_pid_rbfnn;'], ...
    'Description', ['GTM T-2 (NASA, longitudinal) + PID non linéaire + RBFNN adaptatif : ' ...
                    'sujet IN511 adapté au GTM. Lancer main_gtm_pid_rbfnn.m, ou Run.']);

%% ===================== Niveau principal =====================
note(mdl, ['GTM T-2 (NASA, longitudinal) piloté par un PID non linéaire + réseaux RBF adaptatifs' ...
           newline '(sujet IN511 de J. Alvarez, adapté au GTM ; même calcul que controllers/pid_rbfnn.py)'], ...
     [230 -60 1300 -10], 16, 'bold');
note(mdl, ['Utilisation : lancer main_gtm_pid_rbfnn.m (choix du scénario et du correcteur, tracés), ou appuyer ' ...
           'sur Run : init_gtm_pid_rbfnn.m est appelé automatiquement (InitFcn).' newline ...
           'Les 3 parties, de haut en bas : 1 SIMULATION (avion + vent, en bleu), 2 CORRECTEUR PID (orange), ' ...
           '3 RÉSEAUX DE NEURONES RBF (vert). Double-cliquer sur un bloc pour voir son contenu.' newline ...
           'L''avion et le correcteur échangent l''état x et les commandes u par étiquettes (blocs Goto [x], [u] et From).'], ...
     [230 0 1500 55], 11, 'normal');

% ---- PARTIE 1 : simulation ----
zone(mdl, 'PARTIE 1 : SIMULATION (avion GTM T-2 de la NASA + vent)', [220 90 1790 360], SIM.zone);
construire_perturbations([mdl '/Perturbations (vent)'], [300 180 460 270], SIM, B('vent_rafale.m'));
bloc([mdl '/vent_on'], 'simulink/Math Operations/Gain', [540 210 590 240], SIM.bloc, 'Gain', 'vent_on');
note(mdl, ['vent_on = 1 : vent appliqué' newline 'vent_on = 0 : sans vent'], [520 255 720 290], 10, 'normal');
construire_simulateur([mdl '/Simulateur GTM T-2'], [1400 160 1600 290], SIM, B);
bloc([mdl '/Goto x'], 'simulink/Signal Routing/Goto', [1680 215 1720 235], '', 'GotoTag', 'x');
bloc([mdl '/Goto vent'], 'simulink/Signal Routing/Goto', [700 160 750 180], '', 'GotoTag', 'vent');
ligne(mdl, 'Perturbations (vent)/1', 'vent_on/1');
ligne(mdl, 'vent_on/1', 'Simulateur GTM T-2/2', 'vent');
ligne(mdl, 'vent_on/1', 'Goto vent/1');
bloc([mdl '/From u'], 'simulink/Signal Routing/From', [1300 185 1340 205], '', 'GotoTag', 'u');
% Arrêt si l'avion diverge (mêmes seuils que sim/run.py)
bloc([mdl '/From arrêt x'], 'simulink/Signal Routing/From', [940 279 980 299], '', 'GotoTag', 'x', 'ShowName', 'off');
bloc([mdl '/Contrôle à 20 Hz'], 'simulink/Discrete/Zero-Order Hold', [1020 276 1050 302], SIM.bloc, ...
     'SampleTime', 'DT', 'NamePlacement', 'alternate');
bloc([mdl '/From arrêt vent'], 'simulink/Signal Routing/From', [940 304 980 324], '', 'GotoTag', 'vent', 'ShowName', 'off');
bloc([mdl '/Vent du pas précédent'], 'simulink/Discrete/Unit Delay', [1020 301 1050 327], SIM.bloc, ...
     'SampleTime', 'DT', 'InitialCondition', 'zeros(4, 1)');
fonction([mdl '/Arrêt si divergence'], B('sim_divergence.m'), [1100 277 1230 327], SIM.bloc, ...
         {'X_ref', 'ARRET', 'AVION'});
bloc([mdl '/Stop Simulation'], 'simulink/Sinks/Stop Simulation', [1280 287 1310 317], SIM.bloc);
ligne(mdl, 'From arrêt x/1', 'Contrôle à 20 Hz/1');
ligne(mdl, 'Contrôle à 20 Hz/1', 'Arrêt si divergence/1');
ligne(mdl, 'From arrêt vent/1', 'Vent du pas précédent/1');
ligne(mdl, 'Vent du pas précédent/1', 'Arrêt si divergence/2');
ligne(mdl, 'Arrêt si divergence/1', 'Stop Simulation/1');
note(mdl, ['Arrêt si divergence, comme sim/run.py : |h - h_ref| > 100 m,' newline ...
           'α hors de ]-15, 20[ deg ou état non fini (contrôle à 20 Hz).'], [590 287 930 327], 10, 'normal');
ligne(mdl, 'From u/1', 'Simulateur GTM T-2/1', 'u = [δe ; gaz]');
ligne(mdl, 'Simulateur GTM T-2/1', 'Goto x/1', 'x');
note(mdl, ['Vent = [w_x ; w_d ; u_g ; w_g] : vent moyen + rafale « 1 - cos »' newline ...
           '+ turbulence de Dryden (sim/scenarios.py), tenu sur chaque période de 50 ms.'], ...
     [260 120 760 160], 10, 'normal');
note(mdl, ['Avion non linéaire : tables aérodynamiques NASA, 2 moteurs JetCat P70,' newline ...
           'servo de profondeur, masse variable. État x (10) intégré en RK4 (ode4) au pas de 12,5 ms.' newline ...
           'Les commandes u arrivent du correcteur (étiquette u) ; l''état x y repart (étiquette x).'], ...
     [880 120 1380 180], 10, 'normal');

% ---- Consigne ----
zone(mdl, 'CONSIGNE', [20 400 200 640], GRIS.zone);
bloc([mdl '/x_ref'], 'simulink/Sources/Constant', [50 505 140 535], GRIS.bloc, 'Value', 'X_ref');
note(mdl, ['Palier du trim :' newline '800 ft, 75 kt' newline '(h_ref, V_ref)'], [40 550 190 610], 10, 'normal');

% ---- PARTIE 2 : correcteur PID ----
zone(mdl, 'PARTIE 2 : CORRECTEUR PID NON LINÉAIRE (20 Hz)', [220 400 1790 780], PID.zone);
bloc([mdl '/From x'], 'simulink/Signal Routing/From', [240 465 280 485], '', 'GotoTag', 'x');
bloc([mdl '/Échantillonneur 20 Hz'], 'simulink/Discrete/Zero-Order Hold', [310 455 350 495], PID.bloc, 'SampleTime', 'DT');
bloc([mdl '/Goto xk'], 'simulink/Signal Routing/Goto', [380 415 420 435], '', 'GotoTag', 'xk');
fonction([mdl '/Mesures et erreurs'], B('pid_mesures.m'), [450 450 590 590], PID.bloc, {'MODELE'});
ligne(mdl, 'From x/1', 'Échantillonneur 20 Hz/1', 'x');
ligne(mdl, 'Échantillonneur 20 Hz/1', 'Mesures et erreurs/1', 'x_k');
ligne(mdl, 'Échantillonneur 20 Hz/1', 'Goto xk/1');
ligne(mdl, 'x_ref/1', 'Mesures et erreurs/2', 'x_ref');

% Boucle externe : PID altitude et PD vitesse, en blocs Gain pour voir la loi
note(mdl, ['Boucle externe (accélérations voulues) :' newline ...
           'a_h = -Kp_h e_h - Kd_h h'' - Ki_h ∫e_h' newline ...
           'a_t = -Kp_s s - Kd_s e_V,  s = ∫(V - V_ref)'], [640 410 900 460], 10, 'normal');
bloc([mdl '/∫ e_h dt'], 'simulink/Discrete/Discrete-Time Integrator', [680 555 720 595], PID.bloc, ...
     'IntegratorMethod', 'Integration: Forward Euler', 'SampleTime', 'DT', 'InitialCondition', '0');
bloc([mdl '/s = ∫ e_V dt'], 'simulink/Discrete/Discrete-Time Integrator', [680 635 720 675], PID.bloc, ...
     'IntegratorMethod', 'Integration: Forward Euler', 'SampleTime', 'DT', 'InitialCondition', '0');
bloc([mdl '/Kp_h'], 'simulink/Math Operations/Gain', [780 470 830 500], PID.bloc, 'Gain', 'PID.KP_H');
bloc([mdl '/Kd_h'], 'simulink/Math Operations/Gain', [780 515 830 545], PID.bloc, 'Gain', 'PID.KD_H');
bloc([mdl '/Ki_h'], 'simulink/Math Operations/Gain', [780 560 830 590], PID.bloc, 'Gain', 'PID.KI_H');
bloc([mdl '/Kp_s'], 'simulink/Math Operations/Gain', [780 640 830 670], PID.bloc, 'Gain', 'PID.KP_S');
bloc([mdl '/Kd_s'], 'simulink/Math Operations/Gain', [780 690 830 720], PID.bloc, 'Gain', 'PID.KD_S');
bloc([mdl '/a_h'], 'simulink/Math Operations/Sum', [880 505 900 555], PID.bloc, 'Inputs', '---', 'IconShape', 'rectangular');
bloc([mdl '/a_t'], 'simulink/Math Operations/Sum', [880 660 900 700], PID.bloc, 'Inputs', '--', 'IconShape', 'rectangular');
ligne(mdl, 'Mesures et erreurs/1', 'Kp_h/1', 'e_h');
ligne(mdl, 'Mesures et erreurs/1', '∫ e_h dt/1');
ligne(mdl, 'Mesures et erreurs/2', 'Kd_h/1', 'h''');
ligne(mdl, 'Mesures et erreurs/3', 's = ∫ e_V dt/1', 'e_V');
ligne(mdl, 'Mesures et erreurs/3', 'Kd_s/1');
ligne(mdl, '∫ e_h dt/1', 'Ki_h/1', '∫e_h');
ligne(mdl, 's = ∫ e_V dt/1', 'Kp_s/1', 's');
ligne(mdl, 'Kp_h/1', 'a_h/1');
ligne(mdl, 'Kd_h/1', 'a_h/2');
ligne(mdl, 'Ki_h/1', 'a_h/3');
ligne(mdl, 'Kp_s/1', 'a_t/1');
ligne(mdl, 'Kd_s/1', 'a_t/2');

% Compensation de D et inversion du modèle
fonction([mdl '/Inversion du modèle'], B('pid_inversion.m'), [980 480 1140 710], PID.bloc, {'MODELE', 'PID'});
bloc([mdl '/From xk 1'], 'simulink/Signal Routing/From', [920 730 960 750], '', 'GotoTag', 'xk');
ligne(mdl, 'a_h/1', 'Inversion du modèle/1', 'a_h');
ligne(mdl, 'a_t/1', 'Inversion du modèle/2', 'a_t');
ligne(mdl, 'From xk 1/1', 'Inversion du modèle/5');
note(mdl, ['Forces voulues F_t, F_n' newline '(D̂ retranchée), puis' newline ...
           'incidence α_d, assiette θ_d' newline 'et gaz (tables NASA)'], [980 410 1150 475], 10, 'normal');

% Boucle interne : PD d'assiette + « mixer » (moment -> profondeur)
note(mdl, ['Boucle interne (assiette) :' newline 'q''_d = -Kp_θ (θ - θ_d) - Kd_θ q'], ...
     [1200 410 1430 450], 10, 'normal');
bloc([mdl '/From xk 2'], 'simulink/Signal Routing/From', [1190 640 1230 660], '', 'GotoTag', 'xk');
bloc([mdl '/θ'], 'simulink/Signal Routing/Selector', [1260 600 1300 620], PID.bloc, ...
     'InputPortWidth', '10', 'Indices', '6');
bloc([mdl '/q'], 'simulink/Signal Routing/Selector', [1260 680 1300 700], PID.bloc, ...
     'InputPortWidth', '10', 'Indices', '5');
bloc([mdl '/θ - θ_d'], 'simulink/Math Operations/Sum', [1340 520 1360 560], PID.bloc, 'Inputs', '-+', 'IconShape', 'rectangular');
bloc([mdl '/Kp_θ'], 'simulink/Math Operations/Gain', [1390 525 1440 555], PID.bloc, 'Gain', 'PID.KP_TH');
bloc([mdl '/Kd_θ'], 'simulink/Math Operations/Gain', [1390 675 1440 705], PID.bloc, 'Gain', 'PID.KD_TH');
bloc([mdl '/q''_d'], 'simulink/Math Operations/Sum', [1480 530 1500 580], PID.bloc, 'Inputs', '--', 'IconShape', 'rectangular');
fonction([mdl '/Mixer (moment vers profondeur)'], B('pid_mixer.m'), [1540 510 1670 610], PID.bloc, {'MODELE', 'PID'});
bloc([mdl '/From xk 3'], 'simulink/Signal Routing/From', [1470 630 1510 650], '', 'GotoTag', 'xk');
bloc([mdl '/Mux u'], 'simulink/Signal Routing/Mux', [1710 500 1715 650], '', 'Inputs', '2');
ligne(mdl, 'Inversion du modèle/2', 'θ - θ_d/1', 'θ_d');
ligne(mdl, 'From xk 2/1', 'θ/1');
ligne(mdl, 'From xk 2/1', 'q/1');
ligne(mdl, 'θ/1', 'θ - θ_d/2', 'θ');
ligne(mdl, 'θ - θ_d/1', 'Kp_θ/1');
ligne(mdl, 'q/1', 'Kd_θ/1', 'q');
ligne(mdl, 'Kp_θ/1', 'q''_d/1');
ligne(mdl, 'Kd_θ/1', 'q''_d/2');
ligne(mdl, 'q''_d/1', 'Mixer (moment vers profondeur)/1', 'q''_d');
ligne(mdl, 'From xk 3/1', 'Mixer (moment vers profondeur)/2');
ligne(mdl, 'Mixer (moment vers profondeur)/1', 'Mux u/1', 'δe');
ligne(mdl, 'Inversion du modèle/3', 'Mux u/2', 'gaz');
bloc([mdl '/Goto u'], 'simulink/Signal Routing/Goto', [1740 565 1780 585], '', 'GotoTag', 'u');
ligne(mdl, 'Mux u/1', 'Goto u/1', 'u');
bloc([mdl '/Mux consignes'], 'simulink/Signal Routing/Mux', [1180 705 1185 740], '', 'Inputs', '2');
bloc([mdl '/Goto consignes'], 'simulink/Signal Routing/Goto', [1205 713 1275 733], '', 'GotoTag', 'consignes');
ligne(mdl, 'Inversion du modèle/1', 'Mux consignes/1', 'α_d');
ligne(mdl, 'Inversion du modèle/2', 'Mux consignes/2');
ligne(mdl, 'Mux consignes/1', 'Goto consignes/1');

% ---- PARTIE 3 : réseaux de neurones ----
zone(mdl, 'PARTIE 3 : RÉSEAUX DE NEURONES RBF (compensation adaptative D̂, éq. 9 à 11 du sujet)', [450 820 1400 1080], NN.zone);
construire_rbfnn([mdl '/RBFNN altitude'], [700 870 840 940], 'NN_h', NN, B('nn_phi.m'));
construire_rbfnn([mdl '/RBFNN vitesse'], [700 980 840 1050], 'NN_V', NN, B('nn_phi.m'));
ligne(mdl, 'Mesures et erreurs/1', 'RBFNN altitude/1');
ligne(mdl, 'Mesures et erreurs/2', 'RBFNN altitude/2');
ligne(mdl, 's = ∫ e_V dt/1', 'RBFNN vitesse/1');
ligne(mdl, 'Mesures et erreurs/3', 'RBFNN vitesse/2');
ligne(mdl, 'RBFNN altitude/1', 'Inversion du modèle/3', 'D̂_h');
ligne(mdl, 'RBFNN vitesse/1', 'Inversion du modèle/4', 'D̂_V');
bloc([mdl '/Mux D_hat'], 'simulink/Signal Routing/Mux', [900 950 905 1000], '', 'Inputs', '2');
bloc([mdl '/Goto D_hat'], 'simulink/Signal Routing/Goto', [930 965 990 985], '', 'GotoTag', 'D_hat');
ligne(mdl, 'RBFNN altitude/1', 'Mux D_hat/1');
ligne(mdl, 'RBFNN vitesse/1', 'Mux D_hat/2');
ligne(mdl, 'Mux D_hat/1', 'Goto D_hat/1');
note(mdl, ['Un réseau par axe (comme NNx, NNy, NNz du sujet) :' newline ...
           'altitude : entrées (e_h, h''), vitesse : entrées (s, e_V).' newline ...
           'Sortie D̂ = Wᵀφ, retranchée dans les forces voulues.' newline ...
           'D̂ est une compensation apprise, pas une mesure de D :' newline ...
           'en air calme (D = 0), D̂_h monte jusqu''à 60 N.' newline ...
           'bel = 0 : apprentissage coupé, D̂ = 0, PID seul.'], [1040 895 1395 1005], 10, 'normal');

% ---- Enregistrement et affichage ----
zone(mdl, 'ENREGISTREMENT ET AFFICHAGE', [1830 90 2200 1080], GRIS.zone);
noms = {'x', 'X'; 'u', 'U'; 'vent', 'Vent'; 'D_hat', 'D_hat'; 'consignes', 'Consignes'};
for k = 1:size(noms, 1)
    y = 140 + 60*(k - 1);
    bloc([mdl '/From log ' noms{k, 1}], 'simulink/Signal Routing/From', [1850 y 1920 y + 20], '', 'GotoTag', noms{k, 1});
    bloc([mdl '/To Workspace ' noms{k, 2}], 'simulink/Sinks/To Workspace', [2060 y 2150 y + 20], GRIS.bloc, ...
         'VariableName', noms{k, 2}, 'SaveFormat', 'Array', 'SampleTime', 'DT', 'MaxDataPoints', 'inf');
    if any(k == [1 3])   % x et vent sont des colonnes (10 x 1, 4 x 1) : passés en vecteurs 1-D
        r = ['Vecteur 1-D ' noms{k, 1}];  % pour obtenir des tableaux N x 10 et N x 4
        bloc([mdl '/' r], 'simulink/Math Operations/Reshape', [1960 y 2010 y + 20], '', 'OutputDimensionality', '1-D array');
        ligne(mdl, ['From log ' noms{k, 1} '/1'], [r '/1']);
        ligne(mdl, [r '/1'], ['To Workspace ' noms{k, 2} '/1']);
    else
        ligne(mdl, ['From log ' noms{k, 1} '/1'], ['To Workspace ' noms{k, 2} '/1']);
    end
end
bloc([mdl '/Horloge 20 Hz'], 'simulink/Sources/Digital Clock', [1850 440 1900 460], '', 'SampleTime', 'DT');
bloc([mdl '/To Workspace t'], 'simulink/Sinks/To Workspace', [2060 440 2150 460], GRIS.bloc, ...
     'VariableName', 't', 'SaveFormat', 'Array', 'SampleTime', 'DT', 'MaxDataPoints', 'inf');
ligne(mdl, 'Horloge 20 Hz/1', 'To Workspace t/1');
note(mdl, ['Variables (out.X, out.U, ...) échantillonnées' newline 'à 20 Hz, tracées par main_gtm_pid_rbfnn.m'], ...
     [1850 480 2180 515], 10, 'normal');

bloc([mdl '/From aff x'], 'simulink/Signal Routing/From', [1850 600 1890 620], '', 'GotoTag', 'x');
bloc([mdl '/From aff vent'], 'simulink/Signal Routing/From', [1850 650 1890 670], '', 'GotoTag', 'vent');
bloc([mdl '/From aff u'], 'simulink/Signal Routing/From', [1850 700 1890 720], '', 'GotoTag', 'u');
fonction([mdl '/Grandeurs à afficher'], B('aff_grandeurs.m'), [1930 590 2070 770], GRIS.bloc, {'AVION'});
ligne(mdl, 'From aff x/1', 'Grandeurs à afficher/1');
ligne(mdl, 'From aff vent/1', 'Grandeurs à afficher/2');
ligne(mdl, 'From aff u/1', 'Grandeurs à afficher/3');
bloc([mdl '/Vol (h, V, α, θ)'], 'simulink/Sinks/Scope', [2110 590 2150 680], '', 'NumInputPorts', '4');
bloc([mdl '/Commandes (δe, gaz)'], 'simulink/Sinks/Scope', [2110 710 2150 760], '', 'NumInputPorts', '2');
for k = 1:4
    ligne(mdl, sprintf('Grandeurs à afficher/%d', k), sprintf('Vol (h, V, α, θ)/%d', k));
end
ligne(mdl, 'Grandeurs à afficher/5', 'Commandes (δe, gaz)/1');
ligne(mdl, 'Grandeurs à afficher/6', 'Commandes (δe, gaz)/2');
bloc([mdl '/From aff D_hat'], 'simulink/Signal Routing/From', [1850 820 1920 840], '', 'GotoTag', 'D_hat');
bloc([mdl '/RBFNN (D̂_h, D̂_V)'], 'simulink/Sinks/Scope', [2110 815 2150 845], '', 'NumInputPorts', '1');
ligne(mdl, 'From aff D_hat/1', 'RBFNN (D̂_h, D̂_V)/1');
configurer_scope([mdl '/Vol (h, V, α, θ)'], {'h [m]', 'V [m/s]', 'α [deg]', 'θ [deg]'});
configurer_scope([mdl '/Commandes (δe, gaz)'], {'δe appliquée [deg]', 'gaz appliqués [%]'});
configurer_scope([mdl '/RBFNN (D̂_h, D̂_V)'], {'D̂ [N]'});

verifier_branchements(mdl);
set_param(mdl, 'ZoomFactor', 'FitSystem');
save_system(mdl, fichier);
fprintf('Modèle enregistré : %s\n', fichier);
end


%% ===================== Sous-système : un réseau RBF =====================
function construire_rbfnn(chemin, pos, nom, C, fichier_phi)
add_block('built-in/Subsystem', chemin, 'Position', pos, 'BackgroundColor', C.bloc);
bloc([chemin '/e_p'], 'built-in/Inport', [30 83 60 97], '', 'Port', '1');
bloc([chemin '/e_v'], 'built-in/Inport', [30 233 60 247], '', 'Port', '2');
fonction([chemin '/Gaussiennes φ (éq. 9)'], fichier_phi, [140 60 290 140], C.bloc, {nom}, {'NN_X', nom});
bloc([chemin '/D̂ = Wᵀφ (éq. 10)'], 'simulink/Math Operations/Dot Product', [640 80 680 130], C.bloc);
bloc([chemin '/D̂'], 'built-in/Outport', [740 98 770 112], '', 'Port', '1');
bloc([chemin '/e_v(k-1)'], 'simulink/Discrete/Unit Delay', [130 290 170 330], C.bloc, ...
     'InitialCondition', [nom '.ev0'], 'SampleTime', 'DT');
bloc([chemin '/Δe_v'], 'simulink/Math Operations/Sum', [220 230 240 270], C.bloc, 'Inputs', '+-', 'IconShape', 'rectangular');
bloc([chemin '/φ Δe_v'], 'simulink/Math Operations/Product', [340 180 370 240], C.bloc, 'Inputs', '**');
bloc([chemin '/α'], 'simulink/Math Operations/Gain', [410 195 460 225], C.bloc, 'Gain', [nom '.alpha']);
bloc([chemin '/bel'], 'simulink/Math Operations/Gain', [500 195 550 225], C.bloc, 'Gain', 'NN.bel');
bloc([chemin '/W(k+1)'], 'simulink/Math Operations/Sum', [590 190 610 260], C.bloc, 'Inputs', '++', 'IconShape', 'rectangular');
bloc([chemin '/Poids W(k)'], 'simulink/Discrete/Unit Delay', [520 290 570 330], C.bloc, ...
     'InitialCondition', ['zeros(' nom '.n, 1)'], 'SampleTime', 'DT', 'Orientation', 'left');
ligne(chemin, 'e_p/1', 'Gaussiennes φ (éq. 9)/1', 'e_p');
ligne(chemin, 'e_v/1', 'Gaussiennes φ (éq. 9)/2', 'e_v');
ligne(chemin, 'e_v/1', 'Δe_v/1');
ligne(chemin, 'e_v/1', 'e_v(k-1)/1');
ligne(chemin, 'e_v(k-1)/1', 'Δe_v/2');
ligne(chemin, 'Gaussiennes φ (éq. 9)/1', 'D̂ = Wᵀφ (éq. 10)/2', 'φ (70)');
ligne(chemin, 'Gaussiennes φ (éq. 9)/1', 'φ Δe_v/1');
ligne(chemin, 'Δe_v/1', 'φ Δe_v/2', 'Δe_v');
ligne(chemin, 'φ Δe_v/1', 'α/1');
ligne(chemin, 'α/1', 'bel/1');
ligne(chemin, 'bel/1', 'W(k+1)/1', 'ΔW');
ligne(chemin, 'W(k+1)/1', 'Poids W(k)/1');
ligne(chemin, 'Poids W(k)/1', 'W(k+1)/2', 'W(k)');
ligne(chemin, 'Poids W(k)/1', 'D̂ = Wᵀφ (éq. 10)/1');
ligne(chemin, 'D̂ = Wᵀφ (éq. 10)/1', 'D̂/1', 'D̂');
zone(chemin, 'RÉSEAU RBF : 70 gaussiennes (grille 7 x 10), poids W initialement nuls', [10 10 800 470], C.zone);
note(chemin, ['Loi d''adaptation, éq. (11) du sujet : dW/dt = α φ de_v/dt,' newline ...
              'intégrée à 20 Hz : W(k+1) = W(k) + bel α φ (e_v(k) - e_v(k-1)).' newline ...
              'bel = 1 : le réseau apprend ; bel = 0 : W reste nul, D̂ = 0 (PID seul).' newline ...
              'Paramètres (centres, largeurs, α) : structure ' nom ' de init_gtm_pid_rbfnn.m'], ...
     [40 360 620 440], 11, 'normal');
end


%% ===================== Sous-système : perturbations =====================
function construire_perturbations(chemin, pos, C, fichier_rafale)
add_block('built-in/Subsystem', chemin, 'Position', pos, 'BackgroundColor', C.bloc);
zone(chemin, 'PERTURBATIONS : vent = [w_x ; w_d ; u_g ; w_g] (m/s)', [10 10 780 445], C.zone);
bloc([chemin '/Horloge 20 Hz'], 'simulink/Sources/Digital Clock', [40 80 80 100], '', 'SampleTime', 'DT');
fonction([chemin '/Rafale 1 - cos'], fichier_rafale, [130 65 270 115], C.bloc, {'VENT'});
bloc([chemin '/Bruit blanc u'], 'simulink/Sources/Band-Limited White Noise', [40 175 80 205], '', ...
     'Cov', '1', 'Ts', 'DT', 'seed', 'DRYDEN.graine_u');
bloc([chemin '/Dryden H_u(s)'], 'simulink/Continuous/State-Space', [130 170 250 210], C.bloc, ...
     'A', 'DRYDEN.Au', 'B', 'DRYDEN.Bu', 'C', 'DRYDEN.Cu', 'D', '0', 'X0', 'DRYDEN.xu0');
bloc([chemin '/Bruit blanc w'], 'simulink/Sources/Band-Limited White Noise', [40 245 80 275], '', ...
     'Cov', '1', 'Ts', 'DT', 'seed', 'DRYDEN.graine_w');
bloc([chemin '/Dryden H_w(s)'], 'simulink/Continuous/State-Space', [130 240 250 280], C.bloc, ...
     'A', 'DRYDEN.Aw', 'B', 'DRYDEN.Bw', 'C', 'DRYDEN.Cw', 'D', '0', 'X0', 'DRYDEN.xw0');
bloc([chemin '/Mux turbulence'], 'simulink/Signal Routing/Mux', [300 175 305 275], '', 'Inputs', '2');
bloc([chemin '/Turbulence on-off'], 'simulink/Math Operations/Gain', [340 210 390 240], C.bloc, 'Gain', 'VENT.turbulence');
bloc([chemin '/Rafale + turbulence'], 'simulink/Math Operations/Sum', [440 150 460 220], C.bloc, 'Inputs', '++', 'IconShape', 'rectangular');
bloc([chemin '/Vent moyen'], 'simulink/Sources/Constant', [450 40 510 70], C.bloc, 'Value', 'VENT.moyen');
bloc([chemin '/Mux vent'], 'simulink/Signal Routing/Mux', [560 60 565 300], '', 'Inputs', '[2 2]');
bloc([chemin '/Tenu 50 ms'], 'simulink/Discrete/Zero-Order Hold', [610 160 650 200], C.bloc, 'SampleTime', 'DT');
bloc([chemin '/vent'], 'built-in/Outport', [710 173 740 187], '', 'Port', '1');
ligne(chemin, 'Horloge 20 Hz/1', 'Rafale 1 - cos/1', 't');
ligne(chemin, 'Bruit blanc u/1', 'Dryden H_u(s)/1');
ligne(chemin, 'Bruit blanc w/1', 'Dryden H_w(s)/1');
ligne(chemin, 'Dryden H_u(s)/1', 'Mux turbulence/1', 'u_g');
ligne(chemin, 'Dryden H_w(s)/1', 'Mux turbulence/2', 'w_g');
ligne(chemin, 'Mux turbulence/1', 'Turbulence on-off/1');
ligne(chemin, 'Rafale 1 - cos/1', 'Rafale + turbulence/1', '[u_g ; w_g] rafale');
ligne(chemin, 'Turbulence on-off/1', 'Rafale + turbulence/2');
ligne(chemin, 'Vent moyen/1', 'Mux vent/1', '[w_x ; w_d]');
ligne(chemin, 'Rafale + turbulence/1', 'Mux vent/2', '[u_g ; w_g]');
ligne(chemin, 'Mux vent/1', 'Tenu 50 ms/1');
ligne(chemin, 'Tenu 50 ms/1', 'vent/1', 'vent');
note(chemin, ['Rafale « 1 - cos » : VENT.debut, VENT.duree, VENT.amplitude = [u_g ; w_g] au pic.' newline ...
              'Turbulence de Dryden (MIL-F-8785C, basse altitude) : bruit blanc filtré par' newline ...
              '  H_u(s) = 1/(1 + T_u s),   H_w(s) = (1 + √3 T_w s)/(1 + T_w s)²,' newline ...
              '  écarts types réglés dans init_gtm_pid_rbfnn.m (turbulence modérée).' newline ...
              'w_g > 0 : vent vers le bas. Le vent est tenu sur chaque période de 50 ms, comme dans le Python.'], ...
     [30 350 740 430], 11, 'normal');
end


%% ===================== Sous-système : avion GTM T-2 =====================
function construire_simulateur(chemin, pos, C, B)
add_block('built-in/Subsystem', chemin, 'Position', pos, 'BackgroundColor', C.bloc);
bloc([chemin '/u'], 'built-in/Inport', [30 433 60 447], '', 'Port', '1');
bloc([chemin '/vent'], 'built-in/Inport', [30 113 60 127], '', 'Port', '2');
bloc([chemin '/Saturation des commandes'], 'simulink/Discontinuities/Saturation', [110 425 170 455], C.bloc, ...
     'UpperLimit', '[AVION.elevator_max; AVION.throttle_max]', ...
     'LowerLimit', '[AVION.elevator_min; AVION.throttle_min]');
for k = 1:6
    y = [80 200 300 90 260 380];
    xs = [120 120 120 360 360 620];
    bloc(sprintf('%s/From xs %d', chemin, k), 'simulink/Signal Routing/From', [xs(k) y(k) xs(k) + 40 y(k) + 20], '', 'GotoTag', 'xs');
end
fonction([chemin '/Données air (V, α)'], B('sim_air_data.m'), [190 70 320 140], C.bloc, {'AVION'});
fonction([chemin '/Atmosphère'], B('sim_atmosphere.m'), [190 190 320 240], C.bloc, {'AVION'});
fonction([chemin '/Masse et centrage'], B('sim_masse.m'), [190 290 320 360], C.bloc, {'AVION'});
fonction([chemin '/Aérodynamique'], B('sim_aero.m'), [430 80 570 200], C.bloc, {'AVION'});
fonction([chemin '/Moteurs'], B('sim_moteurs.m'), [430 250 570 350], C.bloc, {'AVION'});
fonction([chemin '/Équations du mouvement'], B('sim_equations.m'), [690 150 830 450], C.bloc, {'AVION'});
bloc([chemin '/Intégrateur d''état'], 'simulink/Continuous/Integrator', [890 280 930 320], C.bloc, ...
     'InitialCondition', 'X0', 'LimitOutput', 'on', ...
     'UpperSaturationLimit', 'LIM.x_max', 'LowerSaturationLimit', 'LIM.x_min');
bloc([chemin '/Goto xs'], 'simulink/Signal Routing/Goto', [980 230 1020 250], '', 'GotoTag', 'xs');
bloc([chemin '/x'], 'built-in/Outport', [990 293 1020 307], '', 'Port', '1');

ligne(chemin, 'From xs 1/1', 'Données air (V, α)/1');
ligne(chemin, 'vent/1', 'Données air (V, α)/2', 'vent');
ligne(chemin, 'From xs 2/1', 'Atmosphère/1');
ligne(chemin, 'From xs 3/1', 'Masse et centrage/1');
ligne(chemin, 'From xs 4/1', 'Aérodynamique/1');
ligne(chemin, 'Données air (V, α)/1', 'Aérodynamique/2', 'V');
ligne(chemin, 'Données air (V, α)/2', 'Aérodynamique/3', 'α');
ligne(chemin, 'Atmosphère/1', 'Aérodynamique/4', 'ρ');
ligne(chemin, 'Masse et centrage/2', 'Aérodynamique/5', 'cg');
ligne(chemin, 'From xs 5/1', 'Moteurs/1');
ligne(chemin, 'Aérodynamique/2', 'Moteurs/2', 'q̄');
ligne(chemin, 'Atmosphère/2', 'Moteurs/3', 'p/p0');
ligne(chemin, 'Masse et centrage/2', 'Moteurs/4');
ligne(chemin, 'From xs 6/1', 'Équations du mouvement/1');
ligne(chemin, 'u/1', 'Saturation des commandes/1', 'u');
ligne(chemin, 'Saturation des commandes/1', 'Équations du mouvement/2', 'u saturée');
ligne(chemin, 'Aérodynamique/1', 'Équations du mouvement/3', 'F_aero');
ligne(chemin, 'Moteurs/1', 'Équations du mouvement/4', 'F_moteurs');
ligne(chemin, 'Masse et centrage/1', 'Équations du mouvement/5', 'm');
ligne(chemin, 'Masse et centrage/3', 'Équations du mouvement/6', 'Iyy');
ligne(chemin, 'Moteurs/2', 'Équations du mouvement/7', 'débit');
ligne(chemin, 'Équations du mouvement/1', 'Intégrateur d''état/1', 'dx/dt');
ligne(chemin, 'Intégrateur d''état/1', 'x/1', 'x');
ligne(chemin, 'Intégrateur d''état/1', 'Goto xs/1');

zone(chemin, 'ENVIRONNEMENT ET MASSE', [100 20 350 390], C.zone);
zone(chemin, 'EFFORTS (aéro + moteurs)', [380 20 630 390], C.zone);
zone(chemin, 'NEWTON + INTÉGRATION (RK4)', [640 20 1060 480], C.zone);
note(chemin, ['État x = [x ; h ; u ; w ; q ; θ ; δe ; η1 ; η2 ; carburant]' newline ...
              'x, h : position (m) ; u, w : vitesse en axes avion (m/s) ;' newline ...
              'q, θ : tangage (rad/s, rad) ; δe : profondeur (servo) ;' newline ...
              'η : retard des moteurs ; carburant brûlé (kg).' newline ...
              'Code : dossier gtm/ (port de sim/gtm du Python).'], [100 490 620 580], 11, 'normal');
note(chemin, ['L''intégrateur borne δe aux butées [-30, 20] deg' newline 'et le carburant brûlé à la capacité des réservoirs.'], ...
     [700 490 1040 530], 10, 'normal');
end


%% ===================== Outils =====================
function verifier_branchements(mdl)
% Erreur si une entrée de bloc n'est reliée à rien (à tous les niveaux du modèle)
blocs = find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Type', 'Block');
libres = {};
for i = 1:numel(blocs)
    lh = get_param(blocs{i}, 'LineHandles');
    for j = 1:numel(lh.Inport)
        if lh.Inport(j) < 0 || get_param(lh.Inport(j), 'SrcBlockHandle') < 0
            libres{end + 1} = sprintf('  %s, entrée %d', strrep(blocs{i}, newline, ' '), j); %#ok<AGROW>
        end
    end
end
if ~isempty(libres)
    error('build:branchements', 'Entrées non branchées :\n%s', strjoin(libres, newline));
end
end


function h = bloc(chemin, lib, pos, couleur, varargin)
h = add_block(lib, chemin, 'Position', pos, varargin{:});
if ~isempty(couleur)
    set_param(h, 'BackgroundColor', couleur);
end
end


function fonction(chemin, fichier_code, pos, couleur, parametres, remplacer)
h = add_block('simulink/User-Defined Functions/MATLAB Function', chemin, 'Position', pos);
code = fileread(fichier_code);
if nargin > 5
    code = strrep(code, remplacer{1}, remplacer{2});
end
ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', chemin);
ch.Script = code;
for k = 1:numel(parametres)
    d = find(ch, '-isa', 'Stateflow.Data', 'Name', parametres{k});
    d.Scope = 'Parameter';
end
set_param(h, 'BackgroundColor', couleur);
end


function ligne(sys, src, dst, nom)
h = add_line(sys, src, dst, 'autorouting', 'smart');
if nargin > 3
    set_param(h, 'Name', nom);
end
end


function zone(sys, titre, pos, couleur)
h = add_block('built-in/Area', [sys '/' strrep(titre, '/', '//')], 'Position', pos);
o = get_param(h, 'Object');
o.BackgroundColor = couleur;
o.FontSize = 14;
o.FontWeight = 'bold';
end


function note(sys, texte, pos, taille, graisse)
n = Simulink.Annotation([sys '/note']);
n.Text = texte;
n.Position = pos;
n.FontSize = taille;
n.FontWeight = graisse;
n.HorizontalAlignment = 'left';
end


function configurer_scope(chemin, titres)
cfg = get_param(chemin, 'ScopeConfiguration');
cfg.LayoutDimensions = [numel(titres), 1];
cfg.TimeSpan = 'Auto';
for k = 1:numel(titres)
    cfg.ActiveDisplay = k;
    cfg.Title = titres{k};
    cfg.ShowGrid = true;
end
end
