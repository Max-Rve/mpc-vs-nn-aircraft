function P = gtm_parametres()
%GTM_PARAMETRES Paramètres NASA du GTM T-2 longitudinal, en unités SI.
%   Port de sim/gtm/aircraft/params.py et des tables de sim/gtm/aircraft/aero.py.
%   Sources : NASA GTM_DesignSim (AC_baseparams_T2.m, init_design.m, gtm_design.slx), détaillées
%   dans params.py. Les tables aérodynamiques sont lues dans le même fichier que le Python :
%   sim/gtm/data/T2_polynomial_aerodatabase.mat (aucune copie).

% ---- Unités (sim/gtm/units.py) ----
FT = 0.3048;  LBF = 4.4482216152605;  G_FT = 32.17405;
SLUG = LBF/FT;  LB = SLUG/G_FT;  SLUG_FT2 = SLUG*FT^2;  DEG = pi/180;
P.FT = FT;  P.LBF = LBF;  P.SLUG = SLUG;  P.LB = LB;  P.SLUG_FT2 = SLUG_FT2;
P.g = G_FT*FT;                       % m/s^2
P.KNOT = 1852/3600;                  % m/s
P.rho0 = 0.0023769*SLUG/FT^3;        % kg/m^3, densité au niveau de la mer (atmosphère NASA)

xz = @(pos_ft) [pos_ft(1); pos_ft(3)]*FT;   % x et z d'une position NASA [x y z] en ft

% ---- Masse et inertie à plein carburant (AC_baseparams_T2.m) ----
LE_MAC = 4.5462;  CBAR_FT = 0.9153;
P.mass0 = 57.75/G_FT*SLUG;           % kg
P.Iyy0 = 4.655*SLUG_FT2;             % kg.m^2
P.S = 5.9018*FT^2;                   % m^2, surface de référence
P.cbar = CBAR_FT*FT;                 % m, corde moyenne
P.cg0 = xz([-(LE_MAC + CBAR_FT*0.2199), 0, -0.9761]);   % centre de gravité à plein (21,99 % MAC)
P.cp  = xz([-(LE_MAC + CBAR_FT*0.25),   0, -0.9401]);   % point de référence des moments (25 % MAC)

% ---- Réservoirs : l'arrière se vide en premier ----
P.fuel_fwd = 5.74*LB;  P.fuel_aft = 5.74*LB;
P.fuel_capacity = P.fuel_fwd + P.fuel_aft;
P.pos_fwd = xz([-53.43, 0, -13.86]/12);
P.pos_aft = xz([-62.30, 0, -13.86]/12);
P.Iyy_fuel_coefs = [0.000032526556068, -0.000298176766717, 0.002102173236731];

% ---- Deux moteurs JetCat P70 (masque Engines de gtm_design.slx) ----
P.pos_engine = xz([-51.903, 0, -7.71]/12);
P.engine_pitch = [1.98, 1.95]*DEG;
P.engine_yaw = [2.22, -1.18]*DEG;
P.lag_A = [-1.336, -0.7314; 1, 0];   % retard du second ordre gaz -> régime
P.lag_B = [1; 0];
P.lag_C = [-0.1474, 0.7314];
P.throttle_coefs = [0.000033035538475, -0.008354385314499, 1.191126728328792, 31.518959847101669];
P.thrust_coefs = [0.000014847593013, 0, 0, 0.412662356277121];
P.fuel_flow_coefs = [0.000046800927870, -0.000779344124807, 0.122178501497750];
P.ram_drag_coef = 0.010;

% ---- Servo de profondeur et limites des commandes ----
P.servo_bandwidth = 2*pi*5;          % rad/s (5 Hz)
P.servo_rate = 300*DEG;              % rad/s
P.elevator_min = -30*DEG;  P.elevator_max = 20*DEG;
P.throttle_min = 0;  P.throttle_max = 100;

% ---- Cisaillement du vent près du sol (init_design.m) ----
P.wind_shear = true;
P.runway_alt = 12*FT;                % m

% ---- Tables aérodynamiques NASA, coupe longitudinale (dérapage 0, plan fixe 0) ----
ici = fileparts(mfilename('fullpath'));
d = load(fullfile(ici, '..', '..', 'sim', 'gtm', 'data', 'T2_polynomial_aerodatabase.mat'), ...
         'C6_bas', 'dC3_ele', 'dC3_q');
bas = d.C6_bas;  ele = d.dC3_ele;  dq = d.dC3_q;
j_bas = find(bas.beta == 0, 1);
j_ele = find(ele.beta == 0, 1);
k_stab = find(ele.stab == 0, 1);
na = numel(ele.alpha);  ne = numel(ele.elev);

P.alpha_base = double(bas.alpha(:));                         % deg
P.base = double(reshape(bas.data(:, j_bas, [1 3 5]), [], 3));   % [CX CZ Cm] avion de base
P.alpha_elev = double(ele.alpha(:));
P.elevator = double(ele.elev(:));                            % deg, un segment de profondeur
P.elev = double(reshape(ele.data(:, j_ele, k_stab, :, :), na, ne, 3));
P.alpha_damping = double(dq.alpha(:));
P.qhat = double(dq.qhat(:));                                 % q cbar / (2 V)
P.damping = double(dq.data);                                 % amortissement en tangage
end
