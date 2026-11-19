"""Interface commune à tous les contrôleurs."""
import numpy as np


class Controller:
    """Tout contrôleur (MPC, imitation, adaptatif) hérite de cette classe."""

    def reset(self):
        """Réinitialise l'état interne (appelé au début de chaque scénario)."""
        pass

    def step(self, x: np.ndarray, x_ref: np.ndarray) -> np.ndarray:
        """Retourne la commande u = [delta_e, delta_T] pour l'état x et la consigne x_ref."""
        raise NotImplementedError
