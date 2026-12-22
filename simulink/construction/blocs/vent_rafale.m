function rafale = Rafale_1_moins_cos(t, VENT)
% Rafale discrète « 1 - cos » en axes avion, rafale = [u_g; w_g] (m/s) :
%   pic VENT.amplitude, de VENT.debut à VENT.debut + VENT.duree (sim/gtm/environment/wind.py).
% w_g > 0 : vent vers le bas ; w_g < 0 : ascendance.
if t >= VENT.debut && t <= VENT.debut + VENT.duree
    forme = 0.5*(1 - cos(2*pi*(t - VENT.debut)/VENT.duree));
else
    forme = 0;
end
rafale = forme*VENT.amplitude;
