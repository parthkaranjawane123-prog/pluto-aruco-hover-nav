import asyncio
import collections
import importlib.util
import os
import re
import sys
import time
from pathlib import Path

from ..config import BACKEND_DIR, LOGS_DIR

PORT = int(os.environ.get("PLUTO_GCS_PORT", "8000"))


def sitl_ws():
    from ..config import REPO_DIR, config
    w = config.gcs.get("gazebo", {}).get("workspace")
    return Path(os.path.expanduser(w)) if w else REPO_DIR


def gazebo_domain(configured=None) -> int:
    live = int(os.environ.get("ROS_DOMAIN_ID") or 0)
    dom = int(configured) if configured not in (None, "") else 43
    return dom + 1 if dom == live else dom


def in_sitl(argv: list) -> list:
    from ..config import config
    env_sh = sitl_ws() / "env.sh"
    dom = str(gazebo_domain(config.gcs.get("gazebo", {}).get("domain_id")))
    return ["bash", "-c", 'export ROS_DOMAIN_ID="$1"; source "$0" >/dev/null && shift && exec "$@"', str(env_sh), dom, *argv]


def sitl_ready() -> tuple[bool, str]:
    w = sitl_ws()
    if not (w / "env.sh").is_file():
        return False, f"Gazebo workspace not found: {w}/env.sh ( fleet.yaml gcs.gazebo.workspace )."
    if not (w / "install" / "setup.bash").is_file():
        return False, f"The Gazebo workspace is not built yet: run {w}/build.sh once."
    return True, ""


class Proc:
    def __init__(self, name: str, module: str | None, ws_path: str | None, extra_env: dict | None = None,
                 cmd: list | None = None):
        self.name, self.module, self.ws_path = name, module, ws_path
        self.extra_env = extra_env or {}
        self.cmd = cmd
        self.sitl = False
        self.p: asyncio.subprocess.Process | None = None
        self.tail = collections.deque(maxlen=12)
        self.started = None
        self.exit_code = None
        self._reader = None
        self.logfile = None

    @property
    def running(self) -> bool:
        return self.p is not None and self.p.returncode is None

    def status(self) -> dict:
        return {"running": self.running, "started": self.started, "exit_code": self.exit_code,
                "tail": list(self.tail)[-6:]}

    async def start(self):
        if self.running:
            return
        env = dict(os.environ, PYTHONUNBUFFERED="1", **self.extra_env)
        if self.ws_path:
            env["PLUTO_GCS_WS"] = f"ws://127.0.0.1:{PORT}{self.ws_path}"
        self.tail.clear()
        self.exit_code = None
        argv = self.cmd or [sys.executable, "-m", self.module]
        if self.sitl:
            argv = in_sitl(argv)
        self.p = await asyncio.create_subprocess_exec(
            *argv, cwd=str(BACKEND_DIR), env=env,
            stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT,
            start_new_session=(os.name == "posix"))
        self.started = time.time()
        self._reader = asyncio.create_task(self._read())

    async def _read(self):
        p = self.p
        while True:
            line = await p.stdout.readline()
            if not line:
                break
            text = line.decode(errors="replace").rstrip()
            self.tail.append(text[:240])
            if self.logfile:
                with open(self.logfile, "a") as f:
                    f.write(text + "\n")
        self.exit_code = await p.wait()

    async def stop(self, grace: float = 5.0):
        if not self.running:
            return
        if os.name == "posix":
            import signal
            try:
                os.killpg(self.p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        else:
            self.p.terminate()
        try:
            await asyncio.wait_for(self.p.wait(), grace)
        except asyncio.TimeoutError:
            if os.name == "posix":
                import signal
                try:
                    os.killpg(self.p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            else:
                self.p.kill()
            await self.p.wait()
        self.exit_code = self.p.returncode

    async def restart(self):
        await self.stop()
        await self.start()


def ros_available() -> tuple[bool, str]:
    if importlib.util.find_spec("rclpy") is None:
        return False, ("ROS 2 is not available on this computer, so the GCS cannot reach the drones. Run the GCS on "
                       "the Ubuntu machine with ROS 2 ( Humble or newer ): source /opt/ros/<distro>/setup.bash and "
                       "your workspace, then start the GCS again.")
    return True, ""


async def gazebo_detect() -> dict:
    ok, why = sitl_ready()
    if not ok:
        return {"ros": False, "running": False, "detail": why}
    try:
        p = await asyncio.create_subprocess_exec(*in_sitl(["ros2", "topic", "list"]), stdout=asyncio.subprocess.PIPE,
                                                 stderr=asyncio.subprocess.DEVNULL)
        out, _ = await asyncio.wait_for(p.communicate(), 8)
    except FileNotFoundError:
        return {"ros": False, "running": False, "detail": "The ros2 command is not on PATH: source your ROS 2 setup."}
    except asyncio.TimeoutError:
        return {"ros": True, "running": False, "detail": "ros2 topic list timed out ( is the ROS 2 daemon stuck? )"}
    topics = set(out.decode(errors="replace").split())
    have = {t for t in ("/swarm/status", "/drone/control_state", "/apriltag/poses", "/image_raw", "/gcs/command") if t in topics}
    running = "/swarm/status" in topics and "/drone/control_state" in topics
    spawned = ("/drone/control_state" in topics) + sum(bool(re.fullmatch(r"/pluto_\d+/drone/control_state", t)) for t in topics)
    return {"ros": True, "running": running, "topics": sorted(have), "spawned": spawned,
            "handler": "/gcs/command" in topics, "launched_by_gcs": LAUNCH.running, "launch_drones": LAUNCH.drones,
            "detail": "Gazebo swarm detected." if running else
                      "Gazebo is not running: Start configuration starts it."}


SIM = Proc("simulator", "app.ros.simulator", "/ws/sim")
BRIDGE = Proc("ros2 bridge", "app.ros.bridge_node", "/ws/bridge")
GAZEBO = Proc("gazebo bridge", "app.ros.bridge_node", "/ws/gazebo", {"PLUTO_GCS_ROLE": "gazebo"})
GAZEBO.sitl = True


class GazeboLaunch(Proc):

    def __init__(self):
        super().__init__("gazebo", None, None)
        self.drones = None
        self.sitl = True

    async def launch(self, n: int, max_speed: float):
        await self.stop(grace=30.0)
        busy = ports_in_use(SIM_MSP_PORT, n)
        if busy:
            raise RuntimeError("Gazebo not started: its MSP ports are in use by other programs: " + "; ".join(busy))
        self.drones = n
        from ..config import config
        gz = config.gcs.get("gazebo", {})
        self.extra_env["PLUTO_GCS_SIM"] = "sim2real"
        logd = LOGS_DIR / "gazebo"; logd.mkdir(parents=True, exist_ok=True)
        self.logfile = str(logd / time.strftime("launch_%Y%m%d_%H%M%S.txt"))
        self.extra_env.update({k: "1" for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS")})
        self.extra_env.update(IGN_IP="127.0.0.1", GZ_IP="127.0.0.1")
        nvidia = Path("/usr/share/glvnd/egl_vendor.d/10_nvidia.json")
        if nvidia.is_file():
            self.extra_env.update(__NV_PRIME_RENDER_OFFLOAD="1", __GLX_VENDOR_LIBRARY_NAME="nvidia",
                                  __EGL_VENDOR_LIBRARY_FILENAMES=str(nvidia))
        self.cmd = ["nice", "-n", "0", "ros2", "launch", "pluto_swarm", "gcs.launch.py", f"drones:={n}", f"max_speed:={max_speed}",
                    f"gui:={'true' if gz.get('window', True) else 'false'}",
                    f"camera_model:={gz.get('camera_model', 'synthetic')}"]
        await self.start()


SIM_MSP_PORT = 12323


def ports_in_use(base: int, n: int) -> list:
    import socket
    out = []
    for p in range(base, base + n):
        s = socket.socket()
        try:
            s.bind(("0.0.0.0", p))
        except OSError:
            out.append(str(p))
        finally:
            s.close()
    return out


LAUNCH = GazeboLaunch()
