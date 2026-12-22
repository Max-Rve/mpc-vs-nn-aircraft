function xdot = gtm_equations(x, u, F, m, Iyy, debit, P, brule)
%GTM_EQUATIONS Équations du mouvement longitudinal (Newton) et dynamique des actionneurs.
%   x = [x h u w q theta delta_e eta1 eta2 fuel_used], u = [delta_e_cmd (rad); gaz (%)],
%   F = [Fx; Fz; My] total (aérodynamique + moteurs), m, Iyy, debit de carburant [kg/s].
%   brule = false fige la masse (calcul du trim). Port de derivatives() dans dynamics.py.
uu = x(3);  w = x(4);  q = x(5);  theta = x(6);  delta_e = x(7);  eta = x(8:9);
cth = cos(theta);  sth = sin(theta);

% Newton en axes avion (z vers le bas)
u_dot = F(1)/m - P.g*sth - q*w;
w_dot = F(2)/m + P.g*cth + q*uu;
q_dot = F(3)/Iyy;

% Servo de profondeur : premier ordre à 5 Hz, vitesse limitée, bloqué en butée
vitesse = min(max(P.servo_bandwidth*(u(1) - delta_e), -P.servo_rate), P.servo_rate);
en_butee = (delta_e >= P.elevator_max && vitesse > 0) || (delta_e <= P.elevator_min && vitesse < 0);
if en_butee
    delta_e_dot = 0;
else
    delta_e_dot = vitesse;
end

% Retard du second ordre des moteurs
gaz = min(max(u(2), P.throttle_min), P.throttle_max);
eta_dot = P.lag_A*eta + gaz*P.lag_B;

% Carburant brûlé
if brule && x(10) < P.fuel_capacity
    fuel_dot = debit;
else
    fuel_dot = 0;
end

xdot = [uu*cth + w*sth;      % x'
        uu*sth - w*cth;      % h'
        u_dot; w_dot; q_dot;
        q;                   % theta'
        delta_e_dot;
        eta_dot;
        fuel_dot];
end
