"""Commande par réseaux RBF adaptatifs seuls (sans PID, sans modèle de l'avion) pour le GTM longitudinal.

Suite du PID + RBFNN (branche feat/PID_RBFNN, sujet IN511 de J. Alvarez) : ici, chaque commande est
donnée directement par un réseau RBF qui part de poids nuls et apprend en ligne.

    u = u_trim + W^T phi(z),   W(0) = 0
Au départ, l'avion vole donc avec les commandes du trim (il est stable en boucle ouverte) ; le
réseau apprend ensuite la commande qui ramène l'altitude et la vitesse à leurs consignes. Le
correcteur n'utilise pas de modèle de l'avion : il connaît les commandes du trim, le signe de l'effet
de chaque commande et des gains réglés en simulation.

Réseau (sujet, éq. (9) et (10)) : grille de 7 x 10 gaussiennes sur deux erreurs z = (z1, z2),
divisées par la plage de leurs centres, car elles n'ont pas la même unité :
    phi_j = exp(-((z1 / r1 - mu_1j)^2 + (z2 / r2 - mu_2j)^2) / sigma^2)
    profondeur : z = (e_h, h')         gaz : z = (s, e_V), s = intégrale de (V - V_ref)
Les plages couvrent tout le domaine de vol (+/- 30 m, +/- 6 m/s) : hors de la grille, phi tend vers 0
et le réseau perd son autorité (avec +/- 5 m, l'avion parti 10 m trop haut dérivait jusqu'à 42 m).

Loi d'apprentissage. La loi (11) du sujet, dW/dt = alpha phi d(e_v)/dt, ne suffit pas sans PID : une
fois intégrée, elle ne donne qu'une action dérivée, et rien ne ramène l'avion à son altitude. On
utilise la loi de Lyapunov de la commande adaptative neuronale directe (gradient de eps^2 / 2) :
    dW/dt = Gamma phi eps
où eps est une erreur composite, de signe tel qu'augmenter la commande la réduise :
    profondeur : eps_e = c_q q' + k_hdd h'' + q + k_hd h' + k_h e_h     (delta_e > 0 fait piquer)
    gaz        : eps_t = -(k_vd V'' + c_V V' + e_V)                    (plus de gaz, plus de vitesse)
Les dérivées sont des différences entre deux pas. Si phi variait peu, W^T phi vaudrait
Gamma |phi|^2 fois l'intégrale de eps, c'est-à-dire
    delta_e - delta_e_trim ~ G_e (c_q q + Delta theta + k_hdd h' + k_hd e_h + k_h int e_h)
    gaz - gaz_trim         ~ -G_t (k_vd V' + c_V e_V + int e_V)
soit un PD sur l'assiette, un PID sur l'altitude et un PID sur la vitesse. Les gaussiennes rendent
cette mémoire locale : chaque neurone retient la commande utile dans sa région de l'espace des
erreurs. G = Gamma |phi(0)|^2 est le gain au voisinage de l'équilibre.

Ce qui compte, c'est l'erreur eps sur laquelle le réseau apprend, pas sa taille : de 5 x 5 à
11 x 11 neurones et pour sigma de 0.5 à 2, les résultats changent de moins de 3 % (les erreurs
restent petites devant les plages, donc phi reste proche de phi(0)). Le terme en h'' (action
dérivée sur l'altitude) est le plus utile : sans lui, il fallait une grande raideur en altitude,
qui faisait monter alpha à 16 deg en rafale forte (domaine de vol : 10 deg).
"""

import numpy as np

from sim.config import DT, nominal_trim
from sim.gtm import air_data

# ---- Profondeur ----
# Marges vérifiées (gust, strong_gust, mass_mismatch, 6 tirages de turbulence) : G_E de x0.7 à x1.6,
# C_Q x2, G_T x1.5 et K_VD x2 gardent alpha <= 9.5 deg. K_HDD est le gain critique : alpha reste
# sous 10 deg jusqu'à 0.075 (x1.5) mais monte à 13.4 deg pour 0.09 en turbulence
G_E = 1.0           # rad de profondeur par rad d'assiette près de l'équilibre
C_Q = 0.1           # s, terme en q' (amortissement de l'assiette)
K_HDD = 0.05        # rad.s/m, terme en h'' (action dérivée sur l'altitude)
K_HD = 0.1          # rad/m, raideur en altitude
K_H = 0.02          # rad/(m.s), action intégrale sur l'altitude
NET_E = dict(r1=30.0, r2=6.0)       # plages des centres : e_h [m], h' [m/s]

# ---- Gaz ----
G_T = 3.0           # % de gaz par m de retard s près de l'équilibre
K_VD = 10.0         # s^2, terme en V'' : 30 % de gaz par m/s^2 (compense le retard des moteurs)
C_V = 8.0           # s, terme en V' : 24 % de gaz par m/s d'écart de vitesse
NET_T = dict(r1=30.0, r2=5.0)       # plages des centres : s [m], e_V [m/s]

SIGMA = 1.0
CENTERS = (7, 10)   # grille 7 x 10 = 70 neurones, comme dans le sujet


class RBFNN:
    """Réseau RBF à deux entrées, poids appris en ligne (sortie W^T phi)."""

    def __init__(self, r1, r2, gain, sigma=SIGMA, centers=CENTERS):
        n1, n2 = centers
        self.mu1 = np.repeat(np.linspace(-1.0, 1.0, n1), n2)
        self.mu2 = np.tile(np.linspace(-1.0, 1.0, n2), n1)
        self.r1, self.r2, self.sigma = r1, r2, sigma
        phi0 = self.phi(0.0, 0.0)
        self.Gamma = gain / (phi0 @ phi0)            # gain d'adaptation tel que Gamma |phi(0)|^2 = gain
        self.reset()

    def reset(self):
        self.W = np.zeros(len(self.mu1))

    def phi(self, z1, z2):
        """Fonctions d'activation, éq. (9) du sujet."""
        d2 = (z1 / self.r1 - self.mu1) ** 2 + (z2 / self.r2 - self.mu2) ** 2
        return np.exp(-d2 / self.sigma**2)

    def learn(self, phi, eps_dt):
        """Un pas d'Euler de dW/dt = Gamma phi eps (eps_dt = eps * DT)."""
        self.W = self.W + self.Gamma * phi * eps_dt


class AdaptiveRBFNN:
    """Deux réseaux RBF adaptatifs : un pour la profondeur, un pour les gaz.

    Interface commune : u = step(x, x_ref), x et x_ref états GTM complets (10,), u = [delta_e, gaz].
    """

    name = "rbfnn"

    def __init__(self):
        self.u_trim = nominal_trim().controls.copy()
        self.net_e = RBFNN(**NET_E, gain=G_E)
        self.net_t = RBFNN(**NET_T, gain=G_T)
        self.reset()

    def reset(self):
        self.net_e.reset()
        self.net_t.reset()
        self.e_s = 0.0              # intégrale de l'erreur de vitesse : distance s en retard sur V_ref
        self.prev = None            # (q, h', e_V, variation de e_V) du pas précédent, pour les dérivées

    def step(self, x, x_ref):
        h, u, w, q, theta = x[1:6]
        V, _ = air_data(x, np.zeros(4))                  # le correcteur ne connaît pas le vent
        V_ref, _ = air_data(x_ref, np.zeros(4))
        e_h = h - x_ref[1]
        h_dot = u * np.sin(theta) - w * np.cos(theta)
        e_V = V - V_ref

        # Commande : trim + sortie des réseaux (éq. (10) du sujet)
        phi_e = self.net_e.phi(e_h, h_dot)
        phi_t = self.net_t.phi(self.e_s, e_V)
        command = self.u_trim + np.array([self.net_e.W @ phi_e, self.net_t.W @ phi_t])

        # Apprentissage : dW/dt = Gamma phi eps, dérivées par différence entre deux pas
        if self.prev is None:
            dq = dh_dot = de_V = dde_V = 0.0
        else:
            q0, h_dot0, e_V0, de_V0 = self.prev
            dq, dh_dot, de_V = q - q0, h_dot - h_dot0, e_V - e_V0
            dde_V = de_V - de_V0
        self.net_e.learn(phi_e, C_Q * dq + K_HDD * dh_dot + DT * (q + K_HD * h_dot + K_H * e_h))
        self.net_t.learn(phi_t, -(K_VD * dde_V / DT + C_V * de_V + DT * e_V))

        self.prev = (q, h_dot, e_V, de_V)
        self.e_s += DT * e_V
        return command
