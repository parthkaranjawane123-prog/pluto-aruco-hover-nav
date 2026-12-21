#!/usr/bin/env python3
import math
import threading
from collections import deque

CAMERA_LATENCY_S = 0.08
FILTER_ALPHA = 0.6
FILTER_BETA = 0.15
MAX_EXTRAPOLATION_S = 0.25
MAX_VELOCITY_MPS = 2.0
OUTLIER_JUMP_M = 0.40
OUTLIER_RESET_COUNT = 4
MIN_FRAME_DT_S = 0.015

G = 9.80665
Z_K_POS = 0.25
Z_K_VEL = 0.05
Z_K_BIAS = 0.05
Z_CAM_LATENCY_S = 0.015
ACCEL_MAX_AGE_S = 0.3


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


class AlphaBeta:

    def __init__(self):
        self.x = None
        self.v = 0.0
        self.t = None

    def reset(self, x, t):
        self.x, self.v, self.t = x, 0.0, t

    def predict(self, t):
        if self.x is None:
            return None, 0.0
        dt = clamp(t - self.t, 0.0, MAX_EXTRAPOLATION_S)
        return self.x + self.v * dt, self.v

    def update(self, z, t):
        if self.x is None:
            self.reset(z, t)
            return
        dt = max(t - self.t, MIN_FRAME_DT_S)
        xp = self.x + self.v * dt
        r = z - xp
        self.x = xp + FILTER_ALPHA * r
        self.v = clamp(self.v + (FILTER_BETA / dt) * r, -MAX_VELOCITY_MPS, MAX_VELOCITY_MPS)
        self.t = t


class AccelZ:

    def __init__(self):
        self.z = None
        self.v = 0.0
        self.a = 0.0
        self.bias = 0.0
        self.t = None
        self.acc_t = None
        self.hist = deque(maxlen=50)
        self.lock = threading.Lock()

    def reset(self):
        with self.lock:
            self.z, self.v, self.bias = None, 0.0, 0.0
            self.hist.clear()

    def advance(self, t):
        if self.z is not None and self.t is not None:
            dt = clamp(t - self.t, 0.0, MAX_EXTRAPOLATION_S)
            self.z += self.v * dt + 0.5 * self.a * dt * dt
            self.v += self.a * dt
            self.hist.append((t, self.z))
        self.t = t

    def accel(self, acc_z, roll_deg, pitch_deg, t):
        tilt = math.cos(math.radians(roll_deg)) * math.cos(math.radians(pitch_deg))
        with self.lock:
            self.advance(t)
            self.a = G - acc_z * tilt - self.bias
            self.acc_t = t

    def camera(self, z_cam, t_rx):
        with self.lock:
            if self.acc_t is None:
                return
            self.advance(t_rx)
            if self.z is None:
                self.z, self.v = z_cam, 0.0
                return
            t_meas = t_rx - Z_CAM_LATENCY_S
            z_then = next((z for t, z in reversed(self.hist) if t <= t_meas), self.z)
            r = z_cam - z_then
            self.z += Z_K_POS * r
            self.v += Z_K_VEL * r
            self.bias -= Z_K_BIAS * r

    def predict(self, t):
        with self.lock:
            if self.z is None or self.acc_t is None or t - self.acc_t > ACCEL_MAX_AGE_S:
                return None
            dt = clamp(t - self.t, 0.0, MAX_EXTRAPOLATION_S)
            return self.z + self.v * dt + 0.5 * self.a * dt * dt, self.v + self.a * dt


class StateEstimator:

    def __init__(self, warn=print):
        self.fx, self.fy, self.fz = AlphaBeta(), AlphaBeta(), AlphaBeta()
        self.outliers = 0
        self.warn = warn
        self.az = AccelZ()

    def update_accel(self, acc_z_mps2, roll_deg, pitch_deg, t):
        self.az.accel(acc_z_mps2, roll_deg, pitch_deg, t)

    def estimate(self, t):
        x, vx = self.fx.predict(t)
        y, vy = self.fy.predict(t)
        z, vz = self.fz.predict(t)
        if x is None:
            return None
        fused = self.az.predict(t)
        if fused is not None:
            z, vz = fused
        return x, y, z, vx, vy, vz

    def update(self, points, t_rx):
        t_meas = t_rx - CAMERA_LATENCY_S
        est = self.estimate(t_meas)
        cands = [q for q in points if q[2] > 0.05]
        if not cands:
            return None, False
        if est is not None:
            p = min(cands, key=lambda q: (q[0] - est[0]) ** 2 + (q[1] - est[1]) ** 2 + (q[2] - est[2]) ** 2)
        else:
            p = cands[0]

        if est is not None:
            jump = math.sqrt((p[0] - est[0]) ** 2 + (p[1] - est[1]) ** 2 + (p[2] - est[2]) ** 2)
            if jump > OUTLIER_JUMP_M:
                self.outliers += 1
                if self.outliers < OUTLIER_RESET_COUNT:
                    return p, False
                self.warn(f'{self.outliers} camera jumps in a row, re-initialising filter')
                self.fx.reset(p[0], t_meas)
                self.fy.reset(p[1], t_meas)
                self.fz.reset(p[2], t_meas)
                self.az.reset()
        self.outliers = 0
        self.fx.update(p[0], t_meas)
        self.fy.update(p[1], t_meas)
        self.fz.update(p[2], t_meas)
        self.az.camera(p[2], t_rx)
        return p, True
