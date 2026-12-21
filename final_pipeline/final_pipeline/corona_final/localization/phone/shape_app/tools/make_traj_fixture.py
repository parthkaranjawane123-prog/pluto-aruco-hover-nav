#!/usr/bin/env python3
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
OUT = os.path.join(HERE, "..", "app", "src", "test", "resources", "traj")
sys.path.insert(0, os.path.join(ROOT, "swarm"))
from swarm import formation as fm

CASES = [
    ("line4", "line", [(-0.6, -0.4), (0.5, 0.3), (0.1, -0.5), (-0.2, 0.6)],
     dict(height=1.0, spacing=0.7, heading_deg=20.0, center=(0.1, -0.05)),
     dict(amplitude=0.15, period=5.0, cycles=2.0, phase_step_deg=None, ramp_cycles=0.5)),
    ("circle3", "circle", [(0.3, 0.2), (-0.4, 0.1), (0.0, -0.5)],
     dict(height=1.1, radius=0.45, phase_deg=30.0, center=(0.05, 0.0)),
     dict(amplitude=0.2, period=6.0, cycles=1.5, crests=1, ramp_cycles=0.5)),
    ("line3_step", "line", [(0.0, 0.0), (0.7, 0.1), (-0.7, -0.1)],
     dict(height=0.9, spacing=0.7, heading_deg=0.0, center=(0.0, 0.0)),
     dict(amplitude=0.1, period=4.0, cycles=3.0, phase_step_deg=60.0, ramp_cycles=1.0)),
]


def main():
    os.makedirs(OUT, exist_ok=True)
    for name, task, pads, kw, w in CASES:
        hold = 1.5
        plan = fm.build_plan(task, pads, wave=fm.WaveSpec(axis="z", **w), timing=fm.PlanTiming(hold_s=hold),
                             auto_stretch=False, **kw)
        assert not plan.notes, plan.notes
        from swarm import validator as va
        from swarm.safety import Limits
        rep = va.validate(plan, Limits(x_min=-3, x_max=3, y_min=-3, y_max=3, z_max=3.0))
        bad = [c.name for c in rep.checks if c.blocking and not c.ok and c.name in ("separation_xy", "formation_spacing")]
        assert not bad, (name, bad)
        w0, w1 = plan.seg["wave"]
        taus = [round(0.05 * k, 4) for k in range(int((w1 + 1.0) / 0.05) + 1)]
        samples = []
        for tau in taus:
            if tau >= w1:
                break
            samples.append([tau] + [[list(c) for c in plan.sample(i, tau)] for i in range(plan.n)])
        out = {
            "task": task, "starts": [list(s) for s in plan.starts], "height": kw["height"],
            "center": list(kw["center"]), "heading_deg": kw.get("heading_deg", 0.0), "spacing": kw.get("spacing", 0.65),
            "radius": kw.get("radius", 0.5), "phase_deg": kw.get("phase_deg", 0.0),
            "amplitude": w["amplitude"], "period": w["period"], "cycles": w["cycles"], "ramp_cycles": w["ramp_cycles"],
            "phase_step_deg": w.get("phase_step_deg"), "crests": w.get("crests", 1), "hold_s": hold,
            "assign": plan.assign, "segments": {k: list(v) for k, v in plan.seg.items()}, "samples": samples,
        }
        path = os.path.join(OUT, f"{name}.json")
        with open(path, "w") as f:
            json.dump(out, f)
        print(f"{path}: {len(samples)} samples, assemble {plan.seg['assemble'][1]:.3f} s, wave ends {w1:.3f} s")


if __name__ == "__main__":
    main()
