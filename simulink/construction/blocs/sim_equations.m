function xdot = Equations_du_mouvement(x, u, F_aero, F_moteurs, m, Iyy, debit, AVION)
% Principe fondamental de la dynamique en axes avion (longitudinal) :
%   m (u' + q w) = Fx - m g sin(theta)      m (w' - q u) = Fz + m g cos(theta)      Iyy q' = My
% plus la cinématique (x', h', theta' = q), le servo de profondeur (1er ordre 5 Hz, 300 deg/s),
% le retard du second ordre des moteurs et le carburant brûlé.
% x = [x h u w q theta delta_e eta1 eta2 fuel_used], u = [delta_e_cmd (rad); gaz (%)]
xdot = gtm_equations(x, u, F_aero + F_moteurs, m, Iyy, debit, AVION, true);
