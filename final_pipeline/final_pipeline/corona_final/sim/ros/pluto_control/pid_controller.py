#!/usr/bin/env python3
def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


class PID:
    def __init__(self, kp, ki, kd, i_limit, i_zone):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i_limit, self.i_zone = i_limit, i_zone
        self.i = 0.0

    def reset(self):
        self.i = 0.0

    def set_gains(self, kp, ki, kd):
        self.kp, self.ki, self.kd = kp, ki, kd

    def step(self, err, derr, dt, integrate=True):
        if integrate and abs(err) < self.i_zone:
            self.i = clamp(self.i + self.ki * err * dt, -self.i_limit, self.i_limit)
        return self.kp * err + self.i + self.kd * derr
