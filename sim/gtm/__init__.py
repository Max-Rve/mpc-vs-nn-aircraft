"""NASA GTM T-2 longitudinal simulator with fuel burn (Python port of NASA GTM_DesignSim).

    aircraft/       what characterizes the aircraft (data, aerodynamics, engines, mass, sensors,
                    equations of motion, trim, linearization)
    environment/    external elements (atmosphere, wind)
    simulation.py   time simulation of the aircraft in its environment
    units.py        unit conversions
"""

from sim.gtm.aircraft.dynamics import STATE_NAMES, Trim, air_data, derivatives, linearize, rigid_body_modes, solve_trim
from sim.gtm.aircraft.params import GTM, GTMParams
from sim.gtm.aircraft.sensors import NOISE_STD, measure, outputs
from sim.gtm.environment.wind import dryden_turbulence, one_minus_cosine_gust
from sim.gtm.simulation import LinearPlant, NonlinearPlant
from sim.gtm.units import DEG, FT, KNOT
