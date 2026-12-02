"""Commande figée au trim (boucle ouverte) : l'avion non piloté face à la perturbation."""

from controllers.base import Controller
from scenarios import nominal_trim


class TrimHold(Controller):
    name = "open_loop"

    def step(self, x, x_ref):
        return nominal_trim().controls.copy()
