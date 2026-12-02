"""Commandes figées au trim (boucle ouverte) : l'avion non piloté face à la perturbation."""

from sim.config import nominal_trim


class TrimHold:
    name = "open_loop"

    def reset(self):
        pass

    def step(self, x, x_ref):
        return nominal_trim().controls.copy()
