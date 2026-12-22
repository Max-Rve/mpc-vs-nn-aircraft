%% INIT_GTM_RBFNN  Paramètres du modèle gtm_rbfnn.slx (réseaux RBF seuls, sans PID)
% Lancé par main_gtm_rbfnn.m, et par le modèle lui-même à chaque simulation (InitFcn) : on peut
% donc aussi appuyer directement sur Run dans Simulink.
% Lit dans l'espace de travail, s'ils existent :
%   scenario    'calm', 'gust', 'strong_gust', 'turbulence', 'mass_mismatch' (sim/scenarios.py)
%   correcteur  'rbfnn' (réseaux actifs, bel = 1) ou 'open_loop' (bel = 0 : commandes du trim)
%   vent_on     1 : vent appliqué, 0 : vent coupé (comme le Gain wind_on du prof). Le départ
%               décalé de calm et la masse de mass_mismatch restent.
%   graine      tirage de la turbulence (entier positif ou nul)
% Toutes les valeurs viennent du projet Python (sim/config.py, sim/scenarios.py,
% controllers/rbfnn.py) : les deux simulations donnent les mêmes trajectoires, sauf en turbulence,
% où le bruit blanc est tiré par Simulink et non par numpy (même spectre, autre tirage).

dossier_init = fileparts(mfilename('fullpath'));
addpath(dossier_init, fullfile(dossier_init, 'gtm'));

if ~exist('scenario', 'var'),   scenario = 'gust';    end
if ~exist('correcteur', 'var'), correcteur = 'rbfnn'; end
if ~exist('vent_on', 'var'),    vent_on = 1;          end
if ~exist('graine', 'var'),     graine = 0;           end
% Une valeur restée de l'autre modèle (PID + RBFNN) est remplacée, avec un avertissement
if any(strcmp(correcteur, {'pid', 'pid_rbfnn'}))
    warning('init_gtm_rbfnn:correcteur', ['correcteur = ''%s'' vient de l''autre modèle ' ...
            '(PID + RBFNN) : remplacé par ''rbfnn'''], correcteur);
    correcteur = 'rbfnn';
end
if ~any(strcmp(correcteur, {'rbfnn', 'open_loop'}))
    error('init_gtm_rbfnn:correcteur', 'Correcteur inconnu : %s (choisir rbfnn ou open_loop)', string(correcteur));
end
if ~(isnumeric(graine) && isscalar(graine) && graine >= 0 && graine == fix(graine))
    error('init_gtm_rbfnn:graine', 'graine doit être un entier positif ou nul');
end

%% ---------------- Simulation (sim/config.py) ----------------
DT = 0.05;              % s, période du correcteur (20 Hz)
Ts_sim = DT/4;          % s, pas du solveur ode4 (RK4) : 4 sous-pas par période, comme le Python
tsim = 40;              % s, durée d'un scénario

%% ---------------- Avion ----------------
% MODELE : GTM nominal, connu du correcteur. AVION : avion réel simulé (diffère pour mass_mismatch)
MODELE = gtm_parametres();
TRIM = gtm_trim(MODELE, 75, 800*MODELE.FT);     % palier à 800 ft et 75 kt équivalents
AVION = MODELE;
X_ref = TRIM.state;     % consigne : rester au palier du trim
X0 = TRIM.state;        % état initial
% Limites de l'intégrateur d'état : butées de la profondeur, carburant disponible
LIM.x_min = [-inf(6, 1); AVION.elevator_min; -inf(3, 1)];
LIM.x_max = [inf(6, 1); AVION.elevator_max; inf(2, 1); AVION.fuel_capacity];
% Arrêt si l'avion diverge, mêmes seuils que sim/run.py (H_ERROR_MAX, ALPHA_ABORT de sim/config.py)
ARRET.h_max = 100;                  % m, écart d'altitude au palier
ARRET.alpha = [-15; 20]*pi/180;     % rad, plage d'incidence

%% ---------------- Perturbations (sim/scenarios.py) ----------------
VENT.moyen = [0; 0];            % vent moyen [w_x; w_d] (m/s), nul dans les scénarios
VENT.debut = 5;                 % s, début de la rafale
VENT.duree = 2;                 % s
VENT.amplitude = [0; 0];        % pic de la rafale [u_g; w_g] en axes avion (m/s)
VENT.turbulence = 0;            % 1 : turbulence de Dryden active
switch scenario
    case 'calm'                 % air calme, l'avion part 10 m trop haut et 2 m/s trop vite
        X0(2) = X0(2) + 10;
        X0(3) = X0(3) + 2;
    case {'gust', 'mass_mismatch'}   % rafale « 1 - cos » de 4 m/s vers le bas pendant 2 s
        VENT.amplitude = [0; 4];
    case 'strong_gust'          % ascendance de 8 m/s pendant 1,5 s (w_g < 0 : vent vers le haut)
        VENT.duree = 1.5;
        VENT.amplitude = [0; -8];
    case 'turbulence'           % turbulence de Dryden modérée (MIL-F-8785C)
        VENT.turbulence = 1;
    otherwise
        error('Scénario inconnu : %s', scenario);
end
if strcmp(scenario, 'mass_mismatch')
    AVION.mass0 = 1.1*MODELE.mass0;   % avion réel 10 % plus lourd que le modèle du correcteur
end

% Turbulence de Dryden, modèle basse altitude (environment/wind.py) :
%   H_u(s) = 1/(1 + T_u s),  H_w(s) = (1 + sqrt(3) T_w s)/(1 + T_w s)^2
% Filtres excités par un bruit blanc d'intensité 1 et réglés pour que l'écart type de la sortie
% soit sigma ; état initial tiré dans le régime stationnaire (le Python fait un préchauffage).
if VENT.turbulence && TRIM.altitude > 1000*MODELE.FT
    error('init_gtm_rbfnn:dryden', 'Le modèle de Dryden basse altitude ne vaut qu''en dessous de 1000 ft');
end
h_ft = max(TRIM.altitude/MODELE.FT, 10);
W20 = 30*MODELE.KNOT;                             % vent à 20 ft, turbulence modérée
sigma_w = 0.1*W20;
sigma_u = sigma_w/(0.177 + 0.000823*h_ft)^0.4;
T_u = h_ft/(0.177 + 0.000823*h_ft)^1.2*MODELE.FT/TRIM.airspeed;
T_w = h_ft*MODELE.FT/TRIM.airspeed;
DRYDEN.Au = -1/T_u;                      DRYDEN.Bu = 1;       DRYDEN.Cu = 1;
DRYDEN.Aw = [-2/T_w, -1/T_w^2; 1, 0];    DRYDEN.Bw = [1; 0];  DRYDEN.Cw = [sqrt(3)/T_w, 1/T_w^2];
lyap_c = @(A, B) reshape(-(kron(eye(size(A)), A) + kron(A, eye(size(A))))\reshape(B*B', [], 1), size(A));
Pu = lyap_c(DRYDEN.Au, DRYDEN.Bu);
Pw = lyap_c(DRYDEN.Aw, DRYDEN.Bw);
DRYDEN.Cu = sigma_u/sqrt(DRYDEN.Cu*Pu*DRYDEN.Cu')*DRYDEN.Cu;
DRYDEN.Cw = sigma_w/sqrt(DRYDEN.Cw*Pw*DRYDEN.Cw')*DRYDEN.Cw;
etat_rng = rng;          % état du générateur de l'utilisateur, rendu après le tirage
rng(graine);
DRYDEN.xu0 = sqrt(Pu)*randn;
DRYDEN.xw0 = chol(Pw, 'lower')*randn(2, 1);
rng(etat_rng);
DRYDEN.graine_u = 2*graine + 1;
DRYDEN.graine_w = 2*graine + 2;
DRYDEN.sigma = [sigma_u; sigma_w];

%% ---------------- Correcteur : réseaux RBF seuls (controllers/rbfnn.py) ----------------
RN.bel = double(strcmp(correcteur, 'rbfnn'));   % 0 : poids figés à zéro, commandes du trim
RN.u_trim = TRIM.controls;      % commande de départ [delta_e (rad); gaz (%)] : celle du trim

% Erreur d'apprentissage de la profondeur : eps_e = C_Q q' + K_HDD h'' + q + K_HD h' + K_H e_h
RN.C_Q = 0.1;           % s, terme en q' (amortissement de l'assiette)
RN.K_HDD = 0.05;        % rad.s/m, terme en h'' (action dérivée sur l'altitude)
RN.K_HD = 0.1;          % rad/m, raideur en altitude
RN.K_H = 0.02;          % rad/(m.s), action intégrale sur l'altitude
% Erreur d'apprentissage des gaz : eps_t = -(K_VD V'' + C_V V' + e_V)
RN.K_VD = 10.0;         % s^2, terme en V'' (compense le retard des moteurs)
RN.C_V = 8.0;           % s, terme en V'

% Dérivées par différence entre deux pas (blocs Discrete Derivative). La « valeur précédente » du
% premier pas est la valeur initiale : les premières dérivées sont nulles, comme dans le Python.
[V0, ~] = gtm_air_data(X0, zeros(4, 1), MODELE);
[V_ref, ~] = gtm_air_data(X_ref, zeros(4, 1), MODELE);
RN.q0 = X0(5);
RN.hp0 = X0(3)*sin(X0(6)) - X0(4)*cos(X0(6));
RN.eV0 = V0 - V_ref;

% Réseaux : grille 7 x 10 = 70 gaussiennes, centres normalisés dans [-1, 1]. Les entrées sont
% divisées par la plage de leurs centres (r_p, r_v), qui couvre tout le domaine de vol.
mu1 = repelem(linspace(-1, 1, 7), 10)';
mu2 = repmat(linspace(-1, 1, 10), 1, 7)';
% Profondeur : entrées (e_h [m], h' [m/s]), gain G_E = 1 rad de profondeur par rad d'assiette
NN_e = struct('r_p', 30, 'r_v', 6, 'G', 1.0, 'sigma', 1, 'mu1', mu1, 'mu2', mu2, 'n', 70);
% Gaz : entrées (s = intégrale de e_V [m], e_V [m/s]), gain G_T = 3 % de gaz par m de retard s
NN_t = struct('r_p', 30, 'r_v', 5, 'G', 3.0, 'sigma', 1, 'mu1', mu1, 'mu2', mu2, 'n', 70);
% Gain d'adaptation Gamma tel que Gamma |phi(0)|^2 = G (gain près de l'équilibre)
phi0 = exp(-((0/NN_e.r_p - mu1).^2 + (0/NN_e.r_v - mu2).^2)/NN_e.sigma^2);
NN_e.Gamma = NN_e.G/(phi0'*phi0);
phi0 = exp(-((0/NN_t.r_p - mu1).^2 + (0/NN_t.r_v - mu2).^2)/NN_t.sigma^2);
NN_t.Gamma = NN_t.G/(phi0'*phi0);
clear dossier_init etat_rng h_ft W20 sigma_u sigma_w T_u T_w Pu Pw lyap_c mu1 mu2 V0 phi0

fprintf('init_gtm_rbfnn : scénario %s, correcteur %s (bel = %d), vent_on = %d\n', ...
        scenario, correcteur, RN.bel, vent_on);
