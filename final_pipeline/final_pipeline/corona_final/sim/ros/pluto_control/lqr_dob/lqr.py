import collections
import math

import numpy as np
import scipy.linalg


class AxisLQR:
    def __init__(self, dt, k=0.0096, tau=0.11, drag=0.05, u_delay=0.06, q=(400.0, 2500.0, 100.0, 1.0), r=1.0 / 60.0 ** 2,
                 l_p=0.35, l_v=2.5, u_lim=120.0, i_lim=0.3, l_b=0.0, b_lim=1.0, noise_p0=0.0):
        self.dt, self.k, self.tau, self.drag = dt, k, tau, drag
        self.u_lim, self.i_lim, self.l_p, self.l_v = u_lim, i_lim, l_p, l_v
        self.l_b, self.b_lim = l_b, b_lim
        self.noise_p0 = noise_p0
        Ac = np.array([[0, 1, 0], [0, -drag, 1], [0, 0, -1 / tau]], float)
        Bc = np.array([[0], [0], [k / tau]], float)
        Ec = np.array([[0], [1], [0]], float)
        M = scipy.linalg.expm(np.block([[Ac, Bc, Ec], [np.zeros((2, 5))]]) * dt)
        self.Ad, self.Bd, self.Ed = M[:3, :3], M[:3, 3:4], M[:3, 4]
        A = np.block([[np.ones((1, 1)), np.array([[dt, 0, 0]])], [np.zeros((3, 1)), self.Ad]])
        B = np.vstack([np.zeros((1, 1)), self.Bd])
        self.A_aug, self.B_aug, self.q0, self.r = A, B, np.array(q, float), r
        self.scale = 1.0
        self.set_scale(1.0)
        self.nd = max(0, int(round(u_delay / dt)))
        self.reset()

    def reset(self, p=0.0):
        self.x = np.array([p, 0.0, 0.0])
        self.i = 0.0
        self.b = getattr(self, 'b', 0.0)
        self.u_q = collections.deque([0.0] * self.nd)
        self.hist = collections.deque(maxlen=60)
        self.started = False

    def measure(self, t_now, t_meas, p_meas, w=None, update_b=True):
        if not self.started:
            self.reset(p_meas)
            self.started = True
            self.hist.append((t_now, p_meas))
            return
        p_then = self.x[0]
        for t, p in reversed(self.hist):
            if t <= t_meas:
                p_then = p
                break
        r = p_meas - p_then
        if w is None:
            w = 1.0 / (1.0 + (p_meas / self.noise_p0) ** 2) if self.noise_p0 > 0 else 1.0
        dp = w * self.l_p * r
        self.x[0] += dp
        self.x[1] += w * self.l_v * r
        if self.l_b and update_b:
            self.b = max(-self.b_lim, min(self.b_lim, self.b + w * self.l_b * r))
        self.hist = collections.deque(((t, p + dp) for t, p in self.hist), maxlen=self.hist.maxlen)

    def step(self, t_now, p_ref, v_ref=0.0, a_ref=0.0, integrate=True):
        if not self.started:
            return 0.0
        e = np.array([self.x[0] - p_ref, self.x[1] - v_ref, self.x[2] - a_ref])
        if integrate:
            self.i = max(-self.i_lim, min(self.i_lim, self.i + e[0] * self.dt))
        u_ff = (a_ref + self.drag * v_ref - self.b) / self.k
        u = u_ff - float(self.K @ np.r_[self.i, e])
        u = max(-self.u_lim, min(self.u_lim, u))
        self.u_q.append(u)
        u_applied = self.u_q.popleft() if self.nd else u
        self.x = self.Ad @ self.x + self.Bd.ravel() * u_applied + self.Ed * self.b
        self.hist.append((t_now, self.x[0]))
        return u

    def set_scale(self, scale):
        self.scale = float(scale)
        Q, R = np.diag(self.q0 * self.scale), np.array([[self.r]])
        P = scipy.linalg.solve_discrete_are(self.A_aug, self.B_aug, Q, R)
        self.K = np.linalg.solve(R + self.B_aug.T @ P @ self.B_aug, self.B_aug.T @ P @ self.A_aug).ravel()

    def seed_integral(self, u_bias):
        if self.K[0]:
            self.i = max(-self.i_lim, min(self.i_lim, -u_bias / self.K[0]))
