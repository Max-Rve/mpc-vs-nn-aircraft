"""PID non linéaire + RBFNN adaptatif : sujet IN511 de J. Alvarez (quadrirotor), adapté au GTM longitudinal.

Même architecture que le sujet : une boucle externe (lente) calcule les forces voulues, une boucle
interne (rapide) suit l'assiette qui donne ces forces, et un réseau RBF par axe apprend en ligne un
terme D_hat retranché de la commande, à la place de la perturbation D (vent, erreur de masse...).
D_hat est une compensation apprise, pas une mesure de D : avec la loi (11), il suit surtout la
vitesse verticale, et il n'est pas nul en air calme.

    Sujet (quadrirotor)                      GTM longitudinal (ce fichier)
    -----------------------------------      ------------------------------------------------------
    m v' = -m g e3 + U + D        (éq. 8)    m V' = F_t - m g sin(gamma) + D_V        (le long de V)
                                             m h'' = F_n cos(gamma) + F_t sin(gamma) - m g + D_h
    PID de position sur x, y, z              PID sur l'altitude h ; PD du sujet sur la distance
                                             s = intégrale de (V - V_ref), c'est-à-dire un PI sur V
                                             (la vitesse est du premier ordre, la position ne compte pas)
    U = M(p''_d - Kp e_p - Kd e_v - Ki xi)   mêmes lois, en accélérations voulues a_h et a_t
        + m g e3 - D_hat
    U -> poussée T et angles voulus          (F_t, F_n) -> incidence alpha_d (portance des tables NASA),
                                             gaz (modèle des moteurs), assiette theta_d = alpha_d + gamma
    PD d'attitude : tau = I U_npd + w x Iw   PD d'assiette : M = Iyy q'_d -> profondeur par les tables
    mixer : couples -> vitesses des rotors   de Cm (le « mixer » du GTM)
    3 RBFNN (x, y, z), éq. (9) à (11)        2 RBFNN (h, V), mêmes équations
    m, I constants                           m, Iyy et CG du modèle nominal selon le carburant consommé

Le correcteur ne connaît pas le vent : il calcule V, alpha et gamma à partir de l'état seul (air
calme). Le vent fait donc partie de la perturbation D, comme dans le sujet. Le modèle utilisé pour
l'inversion est le GTM nominal (tables NASA), donc le scénario mass_mismatch est une vraie erreur de
modèle.

RBFNN (sujet, section 5) : phi_j = exp(-(|e_p - mu_1j|^2 + |e_v - mu_2j|^2) / sigma^2), D_hat = W^T phi,
dW/dt = alpha phi d(e_v)/dt. Seule adaptation : e_p et e_v sont divisés par la plage de leurs centres
(r_p, r_v), car ils n'ont pas la même unité. bel = 0 coupe l'apprentissage : avec des poids initiaux
nuls, D_hat reste nul et on obtient le PID seul (comme les scénarios 2 et 3 du projet IN511).
"""

import numpy as np

from sim.config import ALPHA_MAX, ALPHA_MIN, DT
from sim.gtm import GTM, air_data
from sim.gtm.aircraft.aero import aero_coefficients
from sim.gtm.aircraft.engines import engines
from sim.gtm.aircraft.mass import mass_properties
from sim.gtm.environment.atmosphere import atmosphere
from sim.gtm.units import G

# ---- Gains (placement de pôles, comme dans le sujet : Kp = produit des pôles, Kd = somme) ----
# Boucle externe, altitude : PD avec pôles en -1 et -1.5 rad/s ; avec l'intégrale, les trois pôles
# sont en -1.68, -0.64 et -0.19 rad/s
KP_H, KD_H, KI_H = 1.5, 2.5, 0.2
# Boucle externe, vitesse : PD sur s = intégrale de (V - V_ref). Les moteurs répondent en second
# ordre à 0.86 rad/s : en les comptant, les pôles sont en -0.77, -0.22 +/- 0.44j et -0.12 rad/s
# (amortissement 0.46). Des pôles en -0.3 et -0.4 sans les moteurs donnaient un amortissement de 0.07
KP_S, KD_S = 0.03, 0.35
# Boucle interne, assiette : PD avec pôles en -5 et -7 rad/s (oscillation d'incidence du GTM à
# 6.7 rad/s). Plus lente (-4.5 et -6), la rafale forte fait monter l'avion de 4 m au lieu de 1.6 m
KP_TH, KD_TH = 35.0, 12.0

# ---- RBFNN : plages des centres (r_p, r_v), largeur sigma, gain d'adaptation alpha ----
# Sur la vitesse, la loi (11) réduit l'amortissement à cause du retard des moteurs : avec alpha = 0.3,
# une oscillation de période 10 s des gaz restait après la rafale forte ; 0.1 est le compromis
NN_H = dict(r_p=5.0, r_v=3.0, alpha=1.0)       # altitude : e_p = h - h_ref [m], e_v = h' [m/s]
NN_V = dict(r_p=5.0, r_v=2.0, alpha=0.1)       # vitesse : e_p = s [m], e_v = V - V_ref [m/s]
NN_SIGMA = 1.0
NN_CENTERS = (7, 10)                            # grille 7 x 10 = 70 neurones, comme dans le sujet

# Grilles pour inverser le modèle (alpha limité au domaine de vol, comme l'inclinaison du drone)
ALPHA_GRID = np.linspace(ALPHA_MIN, ALPHA_MAX, 61)
ELEVATOR_GRID = np.linspace(GTM.elevator_min, GTM.elevator_max, 101)
THROTTLE_GRID = np.linspace(GTM.throttle_min, GTM.throttle_max, 101)


class RBFNN:
    """Un réseau RBF adaptatif (sujet, éq. (9) à (11)) pour un axe."""

    def __init__(self, r_p, r_v, alpha, sigma=NN_SIGMA, centers=NN_CENTERS, bel=1.0):
        n_p, n_v = centers
        self.mu1 = np.repeat(np.linspace(-1.0, 1.0, n_p), n_v)     # centres en e_p / r_p
        self.mu2 = np.tile(np.linspace(-1.0, 1.0, n_v), n_p)       # centres en e_v / r_v
        self.r_p, self.r_v, self.sigma, self.alpha, self.bel = r_p, r_v, sigma, alpha, bel
        self.reset()

    def reset(self):
        self.W = np.zeros(len(self.mu1))
        self.e_v_prev = None

    def phi(self, e_p, e_v):
        """Fonctions d'activation, éq. (9)."""
        d2 = (e_p / self.r_p - self.mu1) ** 2 + (e_v / self.r_v - self.mu2) ** 2
        return np.exp(-d2 / self.sigma**2)

    def step(self, e_p, e_v):
        """Sortie D_hat = W^T phi (éq. 10), puis adaptation dW/dt = alpha phi d(e_v)/dt (éq. 11).

        d(e_v)/dt est la différence entre deux pas divisée par DT (retard 1/z de la version à la
        lettre) ; intégré par Euler, le pas devient W += alpha phi (e_v[k] - e_v[k-1]).
        """
        phi = self.phi(e_p, e_v)
        D_hat = self.W @ phi
        de_v = 0.0 if self.e_v_prev is None else e_v - self.e_v_prev
        self.W = self.W + self.bel * self.alpha * phi * de_v
        self.e_v_prev = e_v
        return D_hat


class PIDRBFNN:
    """PID non linéaire (boucle externe h, V ; boucle interne theta) + un RBFNN par axe.

    Interface commune : u = step(x, x_ref), x et x_ref états GTM complets (10,), u = [delta_e, gaz].
    """

    name = "pid_rbfnn"

    def __init__(self, bel=1.0, params=GTM):
        self.p = params
        self.bel = bel
        if bel == 0:
            self.name = "pid"
        self.nn_h = RBFNN(**NN_H, bel=bel)
        self.nn_V = RBFNN(**NN_V, bel=bel)
        self.reset()

    def reset(self):
        self.ie_h = 0.0              # intégrale de l'erreur d'altitude (xi du sujet)
        self.e_s = 0.0               # intégrale de l'erreur de vitesse : distance s en retard sur V_ref
        self.nn_h.reset()
        self.nn_V.reset()
        self.D_hat = np.zeros(2)     # dernière estimation [D_h, D_V] (N), pour les tracés

    def step(self, x, x_ref):
        p = self.p
        h, u, w, q, theta, delta_e = x[1:7]
        eta, fuel_used = x[7:9], x[9]

        # Grandeurs vues par le correcteur (sans connaître le vent)
        V, alpha = air_data(x, np.zeros(4))
        V_ref, _ = air_data(x_ref, np.zeros(4))
        gamma = theta - alpha
        rho, pratio, _ = atmosphere(h)
        qbar = 0.5 * rho * V**2
        qhat = q * p.cbar / (2.0 * V)
        m, cg, Iyy = mass_properties(fuel_used, p)
        arm = p.cp - cg                              # transport des moments au CG (dynamics.py)

        # ---- Erreurs (convention du sujet : mesure - consigne) ----
        e_h = h - x_ref[1]
        e_hdot = u * np.sin(theta) - w * np.cos(theta)       # consigne h' = 0 (palier)
        e_V = V - V_ref

        # ---- RBFNN : estimation de la perturbation sur chaque axe ----
        D_h = self.nn_h.step(e_h, e_hdot)
        D_V = self.nn_V.step(self.e_s, e_V)
        self.D_hat = np.array([D_h, D_V])

        # ---- Boucle externe : accélérations voulues (consignes constantes : h''_d = V'_d = 0) ----
        a_h = -KP_H * e_h - KD_H * e_hdot - KI_H * self.ie_h
        a_t = -KP_S * self.e_s - KD_S * e_V

        # Forces voulues dans le repère aérodynamique : gravité compensée, perturbation retranchée
        F_t = m * (a_t + G * np.sin(gamma)) - D_V
        F_n = (m * (a_h + G) - D_h - F_t * np.sin(gamma)) / np.cos(gamma)

        # ---- Transformation en incidence, assiette et gaz voulus ----
        Fx_e, Fz_e, My_e, _, _ = engines(eta, qbar, pratio, cg, p)      # poussée actuelle

        # Incidence qui donne F_n (portance + composante normale de la poussée), bornée au domaine
        C = aero_coefficients(ALPHA_GRID, np.full_like(ALPHA_GRID, qhat), np.full_like(ALPHA_GRID, delta_e))
        X, Z = qbar * p.S * C[:, 0] + Fx_e, qbar * p.S * C[:, 1] + Fz_e
        normal = X * np.sin(ALPHA_GRID) - Z * np.cos(ALPHA_GRID)
        alpha_d = np.interp(F_n, normal, ALPHA_GRID)
        theta_d = alpha_d + gamma

        # Gaz qui donnent F_t à l'incidence voulue (moteurs en régime établi)
        Ca = aero_coefficients(alpha_d, qhat, delta_e)
        eta_ss = np.column_stack([np.zeros_like(THROTTLE_GRID), THROTTLE_GRID / p.lag_C[1]])
        Fx_t, Fz_t, _, _, _ = engines(eta_ss, qbar, pratio, cg, p)
        tangent = ((qbar * p.S * Ca[0] + Fx_t) * np.cos(alpha_d)
                   + (qbar * p.S * Ca[1] + Fz_t) * np.sin(alpha_d))
        throttle = np.interp(F_t, tangent, THROTTLE_GRID)

        # ---- Boucle interne : PD d'assiette (consigne q_d = 0, comme dtheta_d = 0 dans le sujet) ----
        M_req = Iyy * (-KP_TH * (theta - theta_d) - KD_TH * q)

        # Profondeur qui donne ce moment (tables de Cm, moment décroissant avec delta_e)
        n = len(ELEVATOR_GRID)
        Ce = aero_coefficients(np.full(n, alpha), np.full(n, qhat), ELEVATOR_GRID)
        My_a = qbar * p.S * (p.cbar * Ce[:, 2] + arm[1] * Ce[:, 0] - arm[0] * Ce[:, 1])
        elevator = np.interp(M_req - My_e, My_a[::-1], ELEVATOR_GRID[::-1])

        # ---- Intégrateurs (Euler, période DT) ----
        self.ie_h += DT * e_h
        self.e_s += DT * e_V

        return np.array([elevator, throttle])


class PID(PIDRBFNN):
    """Le même correcteur sans apprentissage (bel = 0) : PID non linéaire seul."""

    name = "pid"

    def __init__(self, params=GTM):
        super().__init__(bel=0.0, params=params)
