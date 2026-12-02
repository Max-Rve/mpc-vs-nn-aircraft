"""MPC linéaire sous contraintes, programme quadratique résolu par OSQP (forme creuse).

À chaque pas : observateur -> perturbation d -> cible (x_s, u_s) -> QP sur l'horizon N -> on applique
la première commande (horizon glissant). Tout est en écart au trim.

    min  sum_{k<N} |x_k - x_s|_Q^2 + |u_k - u_s|_R^2 + |u_k - u_{k-1}|_S^2  +  |x_N - x_s|_P^2
         + pénalité des écarts s (linéaire + quadratique)
    s.c. x_0 = x_bar mesuré,  x_{k+1} = Ad x_k + Bd u_k + Ed d + cd       (modèle)
         U_MIN <= u_trim + u_k <= U_MAX,  |u_k - u_{k-1}| <= DU_MAX         (dures)
         ALPHA_MIN - s_a <= alpha_k <= ALPHA_MAX + s_a,  k = 1..N           (souples, s >= 0)
         V_MIN - s_v <= V_k <= V_MAX + s_v
P = solution de Riccati du LQR (cours n°6) : le coût terminal est le coût infini du LQR, et sans
contrainte ni terme S le MPC redonne exactement le LQR (tests/test_controllers.py).

Variables OSQP, normalisées par des échelles typiques (x = Tx x~, u = Tu u~) pour le conditionnement :
z = [x~_0 ... x~_N, u~_0 ... u~_{N-1}, s~_a (N), s~_v (N)]. Les matrices sont construites une fois ;
à chaque pas on ne met à jour que q, l et u (redémarrage à chaud).
"""

import numpy as np
import osqp
import scipy.sparse as sp

from controllers.common import R_U, S_DU, ModelBasedController, state_weight, steady_state_target
from controllers.lqr import lqr_gain
from models.prediction import N_U, N_X
from sim.config import ALPHA_MAX, ALPHA_MIN, DU_MAX, U_MAX, U_MIN
from sim.gtm import DEG

# Vitesse vraie à 800 ft pour 60 et 130 kt équivalents (ETAPES.md)
V_MIN, V_MAX = 31.0, 68.0
X_SCALE = np.array([5.0, 2.0, 1.0, 0.1, 0.05, 0.05, 30.0, 30.0])   # h, u, w, q, theta, de, eta1, eta2
U_SCALE = np.array([0.05, 20.0])                                   # profondeur (rad), gaz (%)
SLACK_SCALE = np.array([1.0 * DEG, 1.0])                           # incidence, vitesse
SLACK_LIN, SLACK_QUAD = 1e3, 1e2                                   # pénalité par unité normalisée
INF = np.inf


class MPC(ModelBasedController):
    name = "mpc"

    def __init__(self, horizon=40, rate_weight=S_DU, constraints=True, dt=None,
                 eps=1e-4, max_iter=4000):
        self.N = int(horizon)
        self.S = np.zeros((N_U, N_U)) if rate_weight is None else np.asarray(rate_weight, dtype=float)
        self.constraints = constraints
        super().__init__(dt)
        self.Q = state_weight(self.model)
        _, self.P = lqr_gain(self.model, self.Q, R_U)
        self.solver_settings = dict(eps_abs=eps, eps_rel=eps, max_iter=max_iter, warm_starting=True,
                                    polishing=False, verbose=False)
        self._scale()
        self._build()

    def _scale(self):
        m = self.model
        Tx, Tu = np.diag(X_SCALE), np.diag(U_SCALE)
        self.Tx_inv, self.Tu_inv = np.diag(1 / X_SCALE), np.diag(1 / U_SCALE)
        self.Ad = self.Tx_inv @ m.Ad @ Tx
        self.Bd = self.Tx_inv @ m.Bd @ Tu
        self.Qs, self.Ps = Tx @ self.Q @ Tx, Tx @ self.P @ Tx
        self.Rs, self.Ss = Tu @ R_U @ Tu, Tu @ self.S @ Tu
        self.C_alpha, self.C_V = m.C_alpha @ Tx, m.C_V @ Tx

    # ---------------------------------------------------------------- indices des variables
    def _ix(self, k):
        return slice(N_X * k, N_X * (k + 1))

    def _iu(self, k):
        o = N_X * (self.N + 1)
        return slice(o + N_U * k, o + N_U * (k + 1))

    def _build(self):
        N = self.N
        nx_tot, nu_tot = N_X * (N + 1), N_U * N
        n_s = 2 * N if self.constraints else 0
        self.nz = nz = nx_tot + nu_tot + n_s
        self.o_u = nx_tot
        self.o_sa, self.o_sv = nx_tot + nu_tot, nx_tot + nu_tot + N

        # ---- coût : 1/2 z' H z + q' z
        H = sp.lil_matrix((nz, nz))
        for k in range(N):
            H[self._ix(k), self._ix(k)] = 2 * self.Qs
        H[self._ix(N), self._ix(N)] = 2 * self.Ps
        S, R = self.Ss, self.Rs
        for k in range(N):
            # u_k apparaît dans deux termes de variation (k et k+1), sauf le dernier
            H[self._iu(k), self._iu(k)] = 2 * R + 2 * S + (2 * S if k < N - 1 else 0)
            if k > 0:
                H[self._iu(k), self._iu(k - 1)] = -2 * S
                H[self._iu(k - 1), self._iu(k)] = -2 * S
        if self.constraints:
            idx = np.arange(self.o_sa, nz)
            H[idx, idx] = 2 * SLACK_QUAD
        self.H = sp.triu(H.tocsc(), format="csc")

        # ---- contraintes l <= A z <= u
        A_eq = sp.lil_matrix((N_X * (N + 1), nz))     # x_0 = x0 ; Ad x_k + Bd u_k - x_{k+1} = -e
        A_eq[0:N_X, self._ix(0)] = np.eye(N_X)
        for k in range(N):
            r = slice(N_X * (k + 1), N_X * (k + 2))
            A_eq[r, self._ix(k)] = self.Ad
            A_eq[r, self._iu(k)] = self.Bd
            A_eq[r, self._ix(k + 1)] = -np.eye(N_X)
        rows = [A_eq]
        if self.constraints:
            A_u = sp.lil_matrix((nu_tot, nz))         # bornes des commandes
            A_du = sp.lil_matrix((nu_tot, nz))        # variations des commandes
            for k in range(N):
                r = slice(N_U * k, N_U * (k + 1))
                A_u[r, self._iu(k)] = np.eye(N_U)
                A_du[r, self._iu(k)] = np.eye(N_U)
                if k > 0:
                    A_du[r, self._iu(k - 1)] = -np.eye(N_U)
            rows += [A_u, A_du]
            for C, o, sc in ((self.C_alpha, self.o_sa, SLACK_SCALE[0]), (self.C_V, self.o_sv, SLACK_SCALE[1])):
                A_lo = sp.lil_matrix((N, nz))         # C x_k + s >= borne basse
                A_hi = sp.lil_matrix((N, nz))         # C x_k - s <= borne haute
                for k in range(N):
                    A_lo[k, self._ix(k + 1)] = C
                    A_hi[k, self._ix(k + 1)] = C
                    A_lo[k, o + k] = sc
                    A_hi[k, o + k] = -sc
                rows += [A_lo, A_hi]
            A_s = sp.lil_matrix((n_s, nz))
            A_s[:, self.o_sa:] = sp.eye(n_s)
            rows.append(A_s)
        self.A = sp.vstack([r.tocsc() for r in rows], format="csc")

        self.solver = osqp.OSQP()
        q0, l0, u0 = self._vectors(np.zeros(N_X), np.zeros(N_X), np.zeros(N_U), np.zeros(2), np.zeros(N_U))
        self.solver.setup(self.H, q0, self.A, l0, u0, **self.solver_settings)

    def _vectors(self, x0, x_s, u_s, d, u_prev):
        """q, l, u en variables normalisées (arguments en écarts physiques au trim)."""
        m, N = self.model, self.N
        x0, x_s = self.Tx_inv @ x0, self.Tx_inv @ x_s
        u_s, u_prev = self.Tu_inv @ u_s, self.Tu_inv @ u_prev
        q = np.zeros(self.nz)
        for k in range(N):
            q[self._ix(k)] = -2 * self.Qs @ x_s
            q[self._iu(k)] = -2 * self.Rs @ u_s
        q[self._ix(N)] = -2 * self.Ps @ x_s
        q[self._iu(0)] += -2 * self.Ss @ u_prev

        e = self.Tx_inv @ (m.Ed @ d + m.cd)
        l_eq = np.concatenate([x0, np.tile(-e, N)])
        lower, upper = [l_eq], [l_eq]
        if self.constraints:
            q[self.o_sa:] = SLACK_LIN
            lo_u, hi_u = self.Tu_inv @ (U_MIN - m.u_trim), self.Tu_inv @ (U_MAX - m.u_trim)
            du = self.Tu_inv @ DU_MAX
            l_du, u_du = np.tile(-du, N), np.tile(du, N)
            l_du[:N_U] += u_prev
            u_du[:N_U] += u_prev
            lower += [np.tile(lo_u, N), l_du]
            upper += [np.tile(hi_u, N), u_du]
            a_off = m.alpha_trim + m.D_alpha @ d
            v_off = m.V_trim + m.D_V @ d
            for lo, hi, off in ((ALPHA_MIN, ALPHA_MAX, a_off), (V_MIN, V_MAX, v_off)):
                lower += [np.full(N, lo - off), np.full(N, -INF)]
                upper += [np.full(N, INF), np.full(N, hi - off)]
            lower.append(np.zeros(2 * N))
            upper.append(np.full(2 * N, INF))
        return q, np.concatenate(lower), np.concatenate(upper)

    def reset(self):
        super().reset()
        self._last_plan = None
        self.solve_status = []
        self.iterations = []

    def control(self, x_bar, r, d):
        m = self.model
        x_s, u_s = steady_state_target(m, d, r)
        q, l, u = self._vectors(x_bar, x_s, u_s, d, self.u_applied_bar)
        self.solver.update(q=q, l=l, u=u)
        res = self.solver.solve(raise_error=False)
        status = str(res.info.status)
        self.solve_status.append(status)
        self.iterations.append(int(res.info.iter))

        if status in ("solved", "solved inaccurate") and res.x is not None:
            plan = res.x[self.o_u:self.o_u + N_U * self.N].reshape(self.N, N_U)
            self._last_plan = plan * U_SCALE
            u_bar = self._last_plan[0]
        elif self._last_plan is not None and len(self._last_plan) > 1:
            self._last_plan = self._last_plan[1:]         # repli : suite du dernier plan valide
            u_bar = self._last_plan[0]
        else:
            u_bar = u_s
        return np.clip(u_bar, U_MIN - m.u_trim, U_MAX - m.u_trim)
