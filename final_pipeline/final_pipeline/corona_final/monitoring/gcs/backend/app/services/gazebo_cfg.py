from ..config import config
from .mission_cfg import CEIL_MARGIN, EDGE, FLOOR, MIN_SPACING, closed_circle


def runner_args(m):
    m = closed_circle(m)
    arena = config.camera_for("gazebo")["arena"]
    args = ["--formation", m["kind"], "--height", str(m["height_m"]),
            "--amp", str(m["amplitude_m"]), "--freq", str(1.0 / m["period_s"]),
            "--speed", str(m["speed_mps"])]
    args += ["--radius", str(m["radius_m"])] if m["kind"] == "circle" else ["--spacing", str(m["spacing_m"])]
    args += ["--cam-x-lim", str(min(-arena["x_min"], arena["x_max"]) - EDGE),
             "--cam-y-lim", str(min(-arena["y_min"], arena["y_max"]) - EDGE),
             "--min-sep", str(MIN_SPACING), "--sep-floor", str(MIN_SPACING),
             "--sep-zlim", f'{FLOOR},{arena.get("z_max", 2.0) - CEIL_MARGIN}',
             "--sep-guard", "on" if m.get("sep_guard") is True else "off", "--stagger"]
    return args
