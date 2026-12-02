"""Modèle de prédiction des correcteurs : GTM linéarisé au trim (gtm.linearize), discrétisé à DT.

États réduits (écarts au trim) : x_bar = [h, u, w, q, theta, delta_e, eta1, eta2] - trim.
La position horizontale x n'agit sur rien (terre plate) et le carburant est figé : ils sont retirés.

    x_bar[k+1] = Ad x_bar[k] + Bd u_bar[k] + Ed_g d[k] + cd
    u_bar = u - u_trim,   d = [u_g, w_g] rafale dans les axes avion (m/s), aussi utilisée comme
    perturbation équivalente estimée (vent, erreur de masse, erreur de modèle).

Sorties linéarisées (avec la rafale) : vitesse air V et incidence alpha
    V_bar     = C_V x_bar + D_V d
    alpha_bar = C_alpha x_bar + D_alpha d
"""

from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from sim.config import DT
from sim.gtm import GTM, air_data, linearize

REDUCED = list(range(1, 9))            # indices dans l'état complet (10,)
REDUCED_NAMES = ("h", "u", "w", "q", "theta", "delta_e", "eta1", "eta2")
N_X, N_U, N_D = 8, 2, 2


@dataclass(frozen=True)
class PredictionModel:
    Ad: np.ndarray
    Bd: np.ndarray
    Ed: np.ndarray          # (8, 2) effet de d = [u_g, w_g]
    cd: np.ndarray
    A: np.ndarray           # modèle continu (pour information)
    B: np.ndarray
    C_V: np.ndarray
    D_V: np.ndarray
    C_alpha: np.ndarray
    D_alpha: np.ndarray
    x_trim: np.ndarray      # (10,)
    u_trim: np.ndarray      # (2,)
    V_trim: float
    alpha_trim: float
    dt: float

    def reduce(self, x):
        """État complet (10,) -> écart réduit (8,)."""
        return np.asarray(x, dtype=float)[..., REDUCED] - self.x_trim[REDUCED]

    def expand(self, x_bar, x_full=None):
        """Écart réduit -> état complet (x et carburant pris dans x_full, sinon au trim)."""
        x = (self.x_trim if x_full is None else np.asarray(x_full, dtype=float)).copy()
        x[REDUCED] = self.x_trim[REDUCED] + x_bar
        return x

    def output_deviation(self, x_ref):
        """Consigne [h, V] en écart au trim, à partir d'un état de référence complet."""
        V_ref, _ = air_data(x_ref, np.zeros(4))
        return np.array([x_ref[1] - self.x_trim[1], V_ref - self.V_trim])


def _jac(fun, x0, h):
    return np.column_stack([(fun(x0 + h * e) - fun(x0 - h * e)) / (2 * h) for e in np.eye(len(x0))])


@lru_cache(maxsize=4)
def _build(trim_key, dt):
    from scenarios import nominal_trim
    trim = nominal_trim()
    lm = linearize(GTM, trim, dt)
    # Les 9 états de lm sont x, h, ..., eta2 : on retire x (colonne nulle, vérifiée)
    if np.max(np.abs(lm.Ad[1:, 0])) > 1e-9:
        raise RuntimeError("La position x agit sur la dynamique : modèle réduit invalide")
    Ad, Bd, Ed, cd = lm.Ad[1:, 1:], lm.Bd[1:], lm.Ed[1:, 2:4], lm.cd[1:]

    x0 = trim.state

    def outs_state(xb):
        return np.array(air_data(np.concatenate([[0.0], x0[1:9] + xb, [x0[9]]]), np.zeros(4)))

    def outs_wind(d):
        return np.array(air_data(x0, np.array([0.0, 0.0, d[0], d[1]])))

    Jx = _jac(outs_state, np.zeros(N_X), 1e-6)
    Jd = _jac(outs_wind, np.zeros(N_D), 1e-6)
    V0, a0 = air_data(x0, np.zeros(4))
    return PredictionModel(Ad, Bd, Ed, cd, lm.A[1:, 1:], lm.B[1:], Jx[0], Jd[0], Jx[1], Jd[1],
                           x0.copy(), trim.controls.copy(), float(V0), float(a0), dt)


def prediction_model(dt=DT) -> PredictionModel:
    return _build("nominal", float(dt))
