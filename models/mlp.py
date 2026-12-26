"""Perceptron multicouche (tanh) et optimiseur Adam, écrits en NumPy.

La loi apprise est v = net(z) - net(z0), où z0 est z avec une erreur de suivi nulle (même perturbation
d). La correction est donc exactement nulle à l'équilibre : le MLP conserve le suivi sans erreur
statique du MPC.
"""

from pathlib import Path

import numpy as np

N_IN, N_OUT = 12, 2                     # z = [x_bar - x_s (8), u_prev - u_s (2), d (2)], v = u - u_s
N_ERR = 10                              # les 10 premières composantes de z sont des erreurs de suivi
WEIGHTS = Path(__file__).with_name("mlp_weights.npz")


class MLP:
    def __init__(self, hidden=(64, 64), seed=0):
        rng = np.random.default_rng(seed)
        sizes = [N_IN, *hidden, N_OUT]
        self.W = [rng.standard_normal((a, b)) / np.sqrt(a) for a, b in zip(sizes[:-1], sizes[1:])]
        self.b = [np.zeros(b) for b in sizes[1:]]
        self.z_std, self.v_std = np.ones(N_IN), np.ones(N_OUT)

    @property
    def n_params(self):
        return sum(w.size for w in self.W) + sum(b.size for b in self.b)

    def _forward(self, s):
        acts = [s]
        for W, b in zip(self.W[:-1], self.b[:-1]):
            acts.append(np.tanh(acts[-1] @ W + b))
        return acts, acts[-1] @ self.W[-1] + self.b[-1]

    def _backward(self, acts, g):
        gW, gb = [None] * len(self.W), [None] * len(self.b)
        for i in range(len(self.W) - 1, -1, -1):
            gW[i], gb[i] = acts[i].T @ g, g.sum(axis=0)
            if i:
                g = (g @ self.W[i].T) * (1.0 - acts[i] ** 2)
        return gW + gb

    def predict(self, z):
        s = np.atleast_2d(z) / self.z_std
        s0 = s.copy()
        s0[:, :N_ERR] = 0.0
        v = (self._forward(s)[1] - self._forward(s0)[1]) * self.v_std
        return v[0] if np.ndim(z) == 1 else v

    def fit(self, Z, V, epochs=60, batch=256, lr=3e-3, seed=0, verbose=False):
        """Régression MSE sur les commandes normalisées, 10 % des données en validation."""
        rng = np.random.default_rng(seed)
        self.z_std, self.v_std = Z.std(axis=0) + 1e-9, V.std(axis=0) + 1e-9
        S, T = Z / self.z_std, V / self.v_std
        S0 = S.copy()
        S0[:, :N_ERR] = 0.0
        idx = rng.permutation(len(S))
        n_val = len(S) // 10
        val, train = idx[:n_val], idx[n_val:]
        params = self.W + self.b
        m1, m2 = [np.zeros_like(p) for p in params], [np.zeros_like(p) for p in params]
        t, history = 0, []
        for epoch in range(epochs):
            lr_e = lr * 0.5 * (1 + np.cos(np.pi * epoch / epochs)) + 1e-5
            rng.shuffle(train)
            for k in range(0, len(train), batch):
                i = train[k:k + batch]
                acts, y = self._forward(S[i])
                acts0, y0 = self._forward(S0[i])
                g = 2 * (y - y0 - T[i]) / (len(i) * N_OUT)
                grads = [a - b for a, b in zip(self._backward(acts, g), self._backward(acts0, g))]
                t += 1
                for p, gr, a, c in zip(params, grads, m1, m2):
                    a += 0.1 * (gr - a)
                    c += 0.001 * (gr * gr - c)
                    p -= lr_e * (a / (1 - 0.9 ** t)) / (np.sqrt(c / (1 - 0.999 ** t)) + 1e-8)
            err = (self._forward(S[val])[1] - self._forward(S0[val])[1]) - T[val]
            history.append(float(np.mean(err ** 2)))
            if verbose and (epoch % 10 == 0 or epoch == epochs - 1):
                print(f"  époque {epoch:3d}  MSE validation (normalisée) = {history[-1]:.2e}")
        return history

    def save(self, path=WEIGHTS):
        data = {f"W{i}": w for i, w in enumerate(self.W)} | {f"b{i}": b for i, b in enumerate(self.b)}
        np.savez(path, z_std=self.z_std, v_std=self.v_std, n_layers=len(self.W), **data)

    @classmethod
    def load(cls, path=WEIGHTS):
        d = np.load(path)
        net = cls()
        n = int(d["n_layers"])
        net.W, net.b = [d[f"W{i}"] for i in range(n)], [d[f"b{i}"] for i in range(n)]
        net.z_std, net.v_std = d["z_std"], d["v_std"]
        return net
