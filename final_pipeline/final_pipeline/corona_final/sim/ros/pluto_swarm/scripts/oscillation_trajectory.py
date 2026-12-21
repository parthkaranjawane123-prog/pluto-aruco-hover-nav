import math


class OscillationTrajectory:

    def __init__(self, amplitude=0.5, frequency=0.2, z_mean=1.5, phase=0.0,
                 x_mean=0.0, y_mean=0.0):
        self.amplitude = float(amplitude)
        self.frequency = float(frequency)
        self.z_mean = float(z_mean)
        self.phase = float(phase)
        self.x_mean = float(x_mean)
        self.y_mean = float(y_mean)

    @property
    def omega(self):
        return 2.0 * math.pi * self.frequency

    @property
    def period(self):
        return 1.0 / self.frequency

    def state(self, t):
        arg = self.omega * t + self.phase
        z = self.z_mean + self.amplitude * math.sin(arg)
        vz = self.amplitude * self.omega * math.cos(arg)
        az = -self.amplitude * self.omega ** 2 * math.sin(arg)
        return z, vz, az


class SetpointGenerator:

    def __init__(self, trajectory, rate_hz=40.0):
        self.traj = trajectory
        self.rate_hz = float(rate_hz)
        self.dt = 1.0 / self.rate_hz
        self.k = 0

    def at_step(self, k):
        t = k * self.dt
        z, vz, az = self.traj.state(t)
        return t, self.traj.x_mean, self.traj.y_mean, z, vz, az

    def next_xyz(self):
        sp = self.at_step(self.k)
        self.k += 1
        return sp

    def at_time(self, t_now):
        self.k = max(0, int(round(t_now / self.dt)))
        return self.next_xyz()

    def reset(self):
        self.k = 0


class Formation:

    def __init__(self, means, amplitude=0.5, frequency=0.2, rate_hz=40.0,
                 phase_step_deg=30.0, order_axis=0, leftmost_is_min=True):
        self.amplitude = amplitude
        self.frequency = frequency
        self.rate_hz = rate_hz

        pts = [tuple(float(c) for c in m) for m in means]
        ordered = sorted(pts, key=lambda m: (m[order_axis], m[0], m[1], m[2]),
                         reverse=not leftmost_is_min)
        self._phase_deg = {m: i * phase_step_deg for i, m in enumerate(ordered)}

    @classmethod
    def from_config(cls, path, means, **overrides):
        import yaml
        with open(path, "r") as f:
            cfg = {**(yaml.safe_load(f) or {}), **overrides}
        keys = ("amplitude", "frequency", "rate_hz", "phase_step_deg",
                "order_axis", "leftmost_is_min")
        return cls(means, **{k: cfg[k] for k in keys if k in cfg})

    def _key(self, mean, tol=1e-6):
        m = tuple(float(c) for c in mean)
        for k in self._phase_deg:
            if all(abs(a - b) <= tol for a, b in zip(k, m)):
                return k
        raise KeyError(f"{list(mean)} is not one of the formation's mean positions")

    def phase_deg(self, mean):
        return self._phase_deg[self._key(mean)]

    def generator_for(self, mean):
        x, y, z = self._key(mean)
        traj = OscillationTrajectory(
            amplitude=self.amplitude, frequency=self.frequency, z_mean=z,
            phase=math.radians(self._phase_deg[(x, y, z)]), x_mean=x, y_mean=y)
        return SetpointGenerator(traj, rate_hz=self.rate_hz)

    def generators_for_assignment(self, assignment):
        return {d: self.generator_for(m) for d, m in assignment.items()}


if __name__ == "__main__":
    means = [[2.0, 1.0, 1.8], [0.0, 0.5, 1.5], [3.0, 0.0, 2.0], [1.0, 2.0, 1.6]]
    formation = Formation(means)
    assignment = {1: means[2], 2: means[0], 3: means[3], 4: means[1]}
    gens = formation.generators_for_assignment(assignment)

    print("drone  mean position        phase")
    for d, m in assignment.items():
        print(f"  {d}    {m}   {formation.phase_deg(m):5.1f} deg")
    print(f"\n  k  " + "  ".join(f"drone{d:>2}" for d in gens) + "   (z in m)")
    for k in range(0, 81, 20):
        print(f"{k:3d}  " + "  ".join(f"{g.at_step(k)[3]:7.3f}" for g in gens.values()))
