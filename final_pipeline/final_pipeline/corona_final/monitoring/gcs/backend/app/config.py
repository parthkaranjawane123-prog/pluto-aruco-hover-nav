import os
from pathlib import Path

import yaml

BACKEND_DIR = Path(__file__).resolve().parents[1]
PROJECT_DIR = BACKEND_DIR.parent
REPO_DIR = PROJECT_DIR.parents[1]
CONFIG_DIR = Path(os.environ.get("PLUTO_GCS_CONFIG", REPO_DIR / "config" / "gcs"))
DATA_DIR = Path(os.environ.get("PLUTO_GCS_DATA", BACKEND_DIR / "data"))
LOGS_DIR = Path(os.environ.get("PLUTO_LOGS", REPO_DIR / "logs" / "runtime"))
FRONTEND_DIST = Path(os.environ.get("PLUTO_GCS_FRONTEND", PROJECT_DIR / "frontend" / "dist"))
DATA_DIR.mkdir(parents=True, exist_ok=True)


def _load(name: str) -> dict:
    with open(CONFIG_DIR / name, "r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


class Config:
    def __init__(self):
        self.fleet = _load("fleet.yaml")
        self.camera = _load("camera.yaml")
        self.thresholds = _load("thresholds.yaml")
        self._fill_ips()
        self.camera_live = _load("camera_live.yaml") if (CONFIG_DIR / "camera_live.yaml").exists() else self.camera
        if os.environ.get("PLUTO_GCS_PING") == "0":
            self.fleet.setdefault("gcs", {}).setdefault("ping", {})["enabled"] = False

    @property
    def drones(self) -> list:
        return self.fleet["drones"]

    def link_config_dir(self) -> Path:
        v = self.fleet.get("gcs", {}).get("elq", {}).get("config_dir")
        return (BACKEND_DIR / Path(os.path.expanduser(v))).resolve() if v else REPO_DIR / "config" / "drones"

    def _fill_ips(self):
        for d in self.fleet.get("drones") or []:
            f = self.link_config_dir() / f"config_{d.get('name')}.yaml"
            try:
                d["ip"] = ((yaml.safe_load(f.read_text()) or {}).get("drone") or {}).get("ip")
            except OSError:
                d["ip"] = None

    def drones_for(self, source: str, n: int | None = None) -> list:
        real = self.fleet["drones"]
        if source == "gazebo":
            n = int(n or self.gcs.get("gazebo", {}).get("drones", len(real)))
            out = []
            for k in range(1, n + 1):
                base = dict(real[k - 1]) if k <= len(real) else {}
                pre = "" if k == 1 else f"/pluto_{k}"
                out.append({**base, "id": k, "name": f"pluto_{k}", "ip": "sim",
                            "tag_id": base.get("tag_id", k - 1), "pose_index": 0,
                            "color": base.get("color", SIM_COLORS[(k - 1) % len(SIM_COLORS)]),
                            "control_state_topic": f"{pre}/drone/control_state",
                            "pose_topic": f"{pre}/apriltag/poses"})
            return out
        if source != "sim":
            return real
        n = int(self.gcs.get("sim", {}).get("drones", len(real)))
        out = [dict(d) for d in real[:n]]
        used = {d["id"] for d in out}
        k = 1
        while len(out) < n:
            while k in used:
                k += 1
            out.append({"id": k, "name": f"Pluto {k}", "ip": "sim", "tag_id": k - 1,
                        "color": SIM_COLORS[(k - 1) % len(SIM_COLORS)],
                        "control_state_topic": f"/pluto_{k}/drone/control_state"})
            used.add(k)
        return out

    def camera_for(self, source: str) -> dict:
        return self.camera_live if source == "real" else self.camera

    @property
    def gcs(self) -> dict:
        return self.fleet.get("gcs", {})

    def gazebo_max(self) -> int:
        return int(self.gcs.get("gazebo", {}).get("max_drones", 10))

    def sim_home(self) -> list:
        n = len(self.drones_for("sim"))
        home = self.camera["arena"].get("home") or []
        if len(home) >= n:
            return home
        a = self.camera["arena"]
        cols = max(1, -(-n // 2))
        dx = min(0.6, (a["x_max"] - a["x_min"] - 0.2) / max(1, cols - 1)) if cols > 1 else 0.0
        y = min(0.55, (a["y_max"] - a["y_min"]) / 2 - 0.1)
        cx = (a["x_max"] + a["x_min"]) / 2
        return [[round(cx + (i % cols - (cols - 1) / 2) * dx, 2), y if i < cols else -y] for i in range(n)]

    def public(self, source: str = "real", n: int | None = None) -> dict:
        return {
            "arena": {**self.camera["arena"], "home": self.sim_home()} if source == "sim" else self.camera_for(source)["arena"],
            "thresholds": self.thresholds,
            "phone_video_url": self.camera_for(source).get("image", {}).get("stream_url", ""),
            "phone_video": bool(self.camera_for(source).get("image", {}).get("stream_url")),
            "drones": [
                {k: d.get(k) for k in ("id", "name", "ip", "color", "tag_id", "control_state_topic")}
                for d in self.drones_for(source, n)
            ],
            "router": {"ip": self.gcs.get("router_ip"), "ssid": self.gcs.get("ssid")},
            "estop_enabled": bool(self.gcs.get("estop", {}).get("enabled")),
        }


SIM_COLORS = ["#4cc9f0", "#a78bfa", "#f472b6", "#e3c9a0", "#5eead4", "#fb923c", "#a3e635", "#f87171", "#60a5fa", "#facc15"]

config = Config()
