""""""MPC linéaire : choisit à chaque pas les meilleures commandes sur 2s, sans écart final.

En écart à la cible stationnaire (xi = x_bar - x_s, v = u_bar - u_s), le modèle est
xi[i+1] = Adxi[i] + Bd v[i]. À chaque pas on résout : min  somme_{i<N} xi'Q xi + v'R v + dv'S dv  +  [xi_N; v_{N-1}]' P [xi_N; v_{N-1}]  + pénalité(s)
    avec contraintes:
    U_MIN <= u <= U_MAX,   |dv| <= DU_MAX                         (contraintes dures)
    ALPHA_MIN - s_a <= alpha <= ALPHA_MAX + s_a,  s_a >= 0         (contraintes souples)
    V_MIN - s_V     <= V     <= V_MAX + s_V,      s_V >= 0

Variables : z = [v_0 ... v_{N-1}, s_a, s_V]. P vient de l'équation de Riccati (equation particulière)) du problème augmenté
[xi, v précédent] : sans contrainte active, le MPC est exactement le LQR avec pénalité de variation.
Les matrices du QP sont constantes, seul le terme linéaire et les bornes changent à chaque pas.
"""

import numpy as np
import osqp
from scipy import sparse
from scipy.linalg import block_diag, solve_discrete_are

from controllers.common import R_U, S_DU, ModelBasedController, state_weight, steady_state_target
from models.prediction import N_U, N_X, REDUCED
from sim.config import ALPHA_MAX, ALPHA_MIN, DU_MAX, U_MAX, U_MIN, V_MAX, V_MIN
from sim.gtm import DEG, air_data

HORIZON = 40                            # pas, soit 2 s à 20 Hz
SLACK_WEIGHT = np.array([1e3, 1e3])     # pénalité de dépassement : alpha (par degré), V (par m/s)


def augmented_riccati(model, Q, R=R_U, S=S_DU):
    """Coût infini avec pénalité de variation, état augmenté [xi, v précédent]. Renvoie (P, K)."""
    Az = block_diag(model.Ad, np.zeros((N_U, N_U)))
    Bz = np.vstack([model.Bd, np.eye(N_U)])
    Qz = block_diag(Q, S)
    Rz = R + S
    Nz = np.vstack([np.zeros((N_X, N_U)), -S])
    P = solve_discrete_are(Az, Bz, Qz, Rz, s=Nz)
    K = np.linalg.solve(Rz + Bz.T @ P @ Bz, Bz.T @ P @ Az + Nz.T)
    return P, K


class MPC(ModelBasedController):
    name = "mpc"

    def __init__(self, horizon=HORIZON):
        super().__init__()
        self.N = N = int(horizon)
        m = self.model
        Q = state_weight(m)
        P, self.K_unconstrained = augmented_riccati(m, Q)

        # Prédiction condensée : [xi_1 ... xi_N] = Phi xi_0 + Gamma V
        powers = [np.eye(N_X)]
        for _ in range(N):
            powers.append(m.Ad @ powers[-1])
        Phi = np.vstack(powers[1:])
        Gamma = np.zeros((N * N_X, N * N_U))
        for i in range(N):
            for j in range(i + 1):
                Gamma[i * N_X:(i + 1) * N_X, j * N_U:(j + 1) * N_U] = powers[i - j] @ m.Bd

        # Variations : dV = D V - E v_prev
        D = np.eye(N * N_U) - np.eye(N * N_U, k=-N_U)
        E = np.zeros((N * N_U, N_U))
        E[:N_U] = np.eye(N_U)

        # État terminal augmenté [xi_N, v_{N-1}] = T_x xi_0 + T_u V
        last = np.zeros((N_U, N * N_U))
        last[:, -N_U:] = np.eye(N_U)
        T_u = np.vstack([Gamma[-N_X:], last])
        T_x = np.vstack([Phi[-N_X:], np.zeros((N_U, N_X))])

        # Coûts d'étape sur xi_1 ... xi_{N-1} (xi_0 est donné, xi_N est dans le terme terminal)
        Qbar = block_diag(*([Q] * (N - 1) + [np.zeros((N_X, N_X))]))
        Rbar = block_diag(*([R_U] * N))
        Sbar = block_diag(*([S_DU] * N))
        H = Gamma.T @ Qbar @ Gamma + Rbar + D.T @ Sbar @ D + T_u.T @ P @ T_u
        self.F_xi = Gamma.T @ Qbar @ Phi + T_u.T @ P @ T_x       # q = F_xi xi_0 + F_prev v_prev
        self.F_prev = -D.T @ Sbar @ E

        # Contraintes
        C_a = np.kron(np.eye(N), m.C_alpha[None, :])
        C_V = np.kron(np.eye(N), m.C_V[None, :])
        self.Ga_phi, self.Gv_phi = C_a @ Phi, C_V @ Phi
        Ga, Gv = C_a @ Gamma / DEG, C_V @ Gamma       # lignes alpha en degrés (conditionnement)
        one, zero = np.ones((N, 1)), np.zeros((N, 1))
        nu = N * N_U
        A = np.block([
            [np.eye(nu), np.zeros((nu, 2))],            # amplitude
            [D, np.zeros((nu, 2))],                     # variation
            [Ga, -one, zero],                           # alpha max
            [Ga, one, zero],                            # alpha min
            [Gv, zero, -one],                           # V max
            [Gv, zero, one],                            # V min
            [np.zeros((2, nu)), np.eye(2)],             # s >= 0
        ])
        P_qp = block_diag(2 * H, 2 * np.diag(SLACK_WEIGHT))
        P_qp = 0.5 * (P_qp + P_qp.T)

        self._q = np.concatenate([np.zeros(nu), SLACK_WEIGHT])
        self._l = np.full(A.shape[0], -np.inf)
        self._u = np.full(A.shape[0], np.inf)
        self.solver = osqp.OSQP()
        self.solver.setup(sparse.triu(sparse.csc_matrix(P_qp), format="csc"), self._q, sparse.csc_matrix(A), self._l, self._u,
                          verbose=False, eps_abs=1e-5, eps_rel=1e-5, max_iter=10000, polishing=True)
        self.n_failures = 0

    def reset(self):
        super().reset()
        self.n_failures = 0

    def solve(self, x_bar, r, d, u_prev_bar):
        """Résout le QP. Toutes les grandeurs sont des écarts au trim ; renvoie u_bar."""
        m, N = self.model, self.N
        x_s, u_s = steady_state_target(m, d, r)
        xi, v_prev = x_bar - x_s, u_prev_bar - u_s

        u_abs_s = m.u_trim + u_s
        alpha_s = m.alpha_trim + m.C_alpha @ x_s + m.D_alpha @ d
        V_s = m.V_trim + m.C_V @ x_s + m.D_V @ d
        rate_c = np.zeros(N * N_U)
        rate_c[:N_U] = v_prev
        # alpha = atan(w/u) s'écarte vite de sa version linéaire quand la vitesse change : on recale la
        # prédiction sur la valeur non linéaire à l'état mesuré (les matrices du QP restent constantes)
        x_full = m.x_trim.copy()
        x_full[REDUCED] += x_bar
        _, alpha_now = air_data(x_full, np.array([0.0, 0.0, d[0], d[1]]))
        bias = alpha_now - (m.alpha_trim + m.C_alpha @ x_bar + m.D_alpha @ d)
        a_free = alpha_s + bias + self.Ga_phi @ xi
        V_free = V_s + self.Gv_phi @ xi
        inf = np.full(N, np.inf)

        nu = N * N_U
        self._q[:nu] = 2 * (self.F_xi @ xi + self.F_prev @ v_prev)
        self._l = np.concatenate([np.tile(U_MIN - u_abs_s, N), rate_c - np.tile(DU_MAX, N),
                                  -inf, (ALPHA_MIN - a_free) / DEG, -inf, V_MIN - V_free, np.zeros(2)])
        self._u = np.concatenate([np.tile(U_MAX - u_abs_s, N), rate_c + np.tile(DU_MAX, N),
                                  (ALPHA_MAX - a_free) / DEG, inf, V_MAX - V_free, inf, np.full(2, np.inf)])
        self.solver.update(q=self._q, l=self._l, u=self._u)
        res = self.solver.solve(raise_error=False)

        if res.info.status.startswith("solved"):
            u_bar = u_s + res.x[:N_U]
        else:                                           # repli : loi sans contraintes, saturée ensuite
            self.n_failures += 1
            u_bar = u_s - self.K_unconstrained @ np.concatenate([xi, v_prev])
        return limit(u_bar, u_prev_bar, m.u_trim)

    def control(self, x_bar, r, d):
        return self.solve(x_bar, r, d, self.u_applied_bar)


def limit(u_bar, u_prev_bar, u_trim):
    """Sécurité commune : limite de variation puis d'amplitude (efface la tolérance du solveur)."""
    u_bar = np.clip(u_bar, u_prev_bar - DU_MAX, u_prev_bar + DU_MAX)
    return np.clip(u_bar, U_MIN - u_trim, U_MAX - u_trim)
