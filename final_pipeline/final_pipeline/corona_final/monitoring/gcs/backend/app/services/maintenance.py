import asyncio
import hashlib
import os
import re
import socket
import struct
import sys
import time
from pathlib import Path

from ..config import BACKEND_DIR, config

MSP_STATUS, MSP_RAW_IMU, MSP_ANALOG = 101, 102, 110
MSP_SET_RAW_RC, MSP_ACC_CALIBRATION = 200, 205
AUX_OFF = 1000
RC_IDLE = [1500, 1500, 1000, 1500, AUX_OFF, AUX_OFF, AUX_OFF, AUX_OFF]
RC_GYRO_CAL = [1500, 1000, 1000, 1000, AUX_OFF, AUX_OFF, AUX_OFF, AUX_OFF]
FLASHER = BACKEND_DIR / "tools" / "stm32_wifi_flash.py"


def mcfg() -> dict:
    return config.gcs.get("maintenance", {})


def port() -> int:
    return int(mcfg().get("port", 23))


def _resolve(v: str) -> Path:
    p = Path(os.path.expanduser(v))
    return p if p.is_absolute() else (BACKEND_DIR / p).resolve()


def firmware() -> dict:
    p = _resolve(mcfg().get("firmware", ""))
    if not p.is_file():
        return {"path": str(p), "name": p.name, "ok": False, "detail": f"Firmware image not found: {p}"}
    data = p.read_bytes()
    return {"path": str(p), "name": p.name, "ok": True, "size": len(data),
            "sha256": hashlib.sha256(data).hexdigest()[:8]}


MAX_IMAGE = 126 * 2048
UPLOADS: dict = {}


def hex_to_bin(text: str) -> bytes:
    mem, base, ended = {}, 0, False
    for n, line in enumerate(text.split(), 1):
        if ended or not line.startswith(":"):
            raise ValueError(f"line {n} is not Intel HEX")
        r = bytes.fromhex(line[1:])
        if len(r) < 5 or len(r) != r[0] + 5 or sum(r) & 0xFF:
            raise ValueError(f"line {n} is damaged ( checksum )")
        kind, data = r[3], r[4:-1]
        if kind == 0:
            at = base + (r[1] << 8 | r[2]) - 0x08000000
            if at < 0 or at + len(data) > MAX_IMAGE:
                raise ValueError("it writes outside the program flash")
            for i, b in enumerate(data):
                mem[at + i] = b
        elif kind == 1:
            ended = True
        elif kind in (2, 4):
            if len(data) != 2:
                raise ValueError(f"line {n} is damaged")
            base = int.from_bytes(data, "big") << (4 if kind == 2 else 16)
        elif kind not in (3, 5):
            raise ValueError(f"line {n} has an unknown record")
    if not ended or not mem:
        raise ValueError("the file is incomplete")
    out = bytearray(b"\xff" * (max(mem) + 1))
    for i, b in mem.items():
        out[i] = b
    return bytes(out)


def accept_upload(name: str, data: bytes) -> dict:
    from ..config import DATA_DIR
    name = re.sub(r"[^A-Za-z0-9._-]", "_", os.path.basename(name.replace("\\", "/")))[-80:]
    low = name.lower()
    if low.endswith(".hex"):
        try:
            data = hex_to_bin(data.decode("ascii"))
        except ValueError as e:
            raise ValueError(f"Not a valid .hex file: {e}.")
        name = name[:-4] + ".bin"
    elif not low.endswith(".bin"):
        raise ValueError("Choose a .bin or .hex firmware file.")
    if len(data) > MAX_IMAGE:
        raise ValueError(f"Too large: {len(data) // 1024} KB, the program flash is {MAX_IMAGE // 1024} KB. "
                         "( A 256 KB whole-flash backup also holds one drone's settings and cannot be flashed here. )")
    if len(data) < 16384:
        raise ValueError("Too small to be a drone firmware.")
    sp, rv = struct.unpack("<II", data[:8])
    sp_ok = 0x20000000 < sp <= 0x2000A000 or 0x10000000 < sp <= 0x10002000
    if not sp_ok or not rv & 1 or not 0x08000000 <= rv < 0x08000000 + len(data):
        raise ValueError("Not an STM32F303 firmware that starts at 0x08000000.")
    sha = hashlib.sha256(data).hexdigest()
    p = DATA_DIR / "firmware" / sha[:8] / name
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_bytes(data)
    UPLOADS[sha] = p.resolve()
    return {"id": sha, "name": name, "ok": True, "size": len(data), "sha256": sha[:8]}


def chosen(fid: str) -> dict:
    p = UPLOADS.get(fid)
    if p is None or not p.is_file() or hashlib.sha256(p.read_bytes()).hexdigest() != fid:
        return {"ok": False, "detail": "The chosen firmware file is no longer there: choose it again."}
    return {"path": str(p), "name": p.name, "ok": True, "size": p.stat().st_size, "sha256": fid[:8]}


def msp(cmd: int, payload: bytes = b"") -> bytes:
    c = len(payload) ^ cmd
    for b in payload:
        c ^= b
    return b"$M<" + bytes([len(payload), cmd]) + payload + bytes([c & 0xFF])


def rc(ch) -> bytes:
    return msp(MSP_SET_RAW_RC, struct.pack("<8H", *ch))


class Msp:
    def __init__(self, ip: str):
        self.s = socket.create_connection((ip, port()), 3)
        self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.buf = b""

    def close(self):
        try:
            self.s.close()
        except OSError:
            pass

    def send(self, b: bytes):
        self.s.sendall(b)

    def ask(self, cmd: int, timeout: float = 1.0) -> bytes | None:
        self.send(msp(cmd))
        end = time.time() + timeout
        while time.time() < end:
            i = self.buf.find(b"$M>")
            if i >= 0 and len(self.buf) >= i + 5:
                n, c = self.buf[i + 3], self.buf[i + 4]
                if len(self.buf) >= i + 6 + n:
                    payload = self.buf[i + 5:i + 5 + n]
                    self.buf = self.buf[i + 6 + n:]
                    if c == cmd:
                        return payload
                    continue
            self.s.settimeout(max(0.01, end - time.time()))
            try:
                d = self.s.recv(4096)
            except socket.timeout:
                break
            if not d:
                break
            self.buf += d
        return None

    def volts(self) -> float | None:
        p = self.ask(MSP_ANALOG)
        if not p:
            return None
        if len(p) >= 10:
            return round(struct.unpack_from("<H", p)[0] / 1000.0, 2)
        return round(p[0] / 10.0, 2)

    def imu(self) -> dict | None:
        p = self.ask(MSP_RAW_IMU)
        if not p or len(p) < 12:
            return None
        v = struct.unpack_from("<6h", p)
        return {"acc": list(v[:3]), "gyro": list(v[3:6])}


def imu_mean(m: Msp, n: int = 10) -> dict | None:
    got = [x for x in (m.imu() for _ in range(n)) if x]
    if not got:
        return None
    return {k: [round(sum(g[k][i] for g in got) / len(got), 1) for i in range(3)] for k in ("acc", "gyro")}


async def _reachable(ip: str, timeout: float = 1.0) -> bool:
    try:
        p = await asyncio.create_subprocess_exec("ping", "-c", "1", "-W", str(int(max(1, timeout))), ip,
                                                 stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL)
        return await asyncio.wait_for(p.wait(), timeout + 2) == 0
    except Exception:
        return False


async def _holders() -> dict:
    try:
        p = await asyncio.create_subprocess_exec("ss", "-tnpH", "state", "established", f"( dport = :{port()} )",
                                                 stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL)
        out, _ = await asyncio.wait_for(p.communicate(), 4)
    except Exception:
        return {}
    held = {}
    for line in out.decode(errors="replace").splitlines():
        parts = line.split()
        if len(parts) < 4:
            continue
        ip = parts[3].rsplit(":", 1)[0]
        m = re.search(r'users:\(\("([^"]+)",pid=(\d+)', line)
        held[ip] = f"{m.group(1)} pid {m.group(2)}" if m else "another program"
    return held


def _gcs_flying(state, did) -> bool:
    d = state.drones.get(did) if state else None
    if d is None:
        return False
    s = d.snapshot() if hasattr(d, "snapshot") else vars(d)
    return bool(s.get("armed") or s.get("flying"))


async def scan(state=None) -> list:
    drones = config.drones_for("real")
    async def _vis(d):
        return bool(d.get("ip")) and await _reachable(d["ip"])
    ok = await asyncio.gather(*(_vis(d) for d in drones))
    held = await _holders()
    from . import elq
    linked = set(elq.links_running())
    out = []
    for d, vis in zip(drones, ok):
        why = ""
        if d.get("name") in linked:
            why = "its elq_link.py is running: Disconnect drones ( or stop that link ) first"
        elif not d.get("ip"):
            why = f"no IP: add config/drones/config_{d.get('name')}.yaml"
        elif not vis:
            why = "not answering on Wi-Fi"
        elif d["ip"] in held:
            why = f"in use by {held[d['ip']]}: stop its flight link first"
        elif _gcs_flying(state, d["id"]):
            why = "armed or flying"
        out.append({"id": d["id"], "name": d.get("name", f"drone{d['id']}"), "ip": d["ip"], "color": d.get("color"),
                    "visible": vis, "busy": why if (vis or d.get("name") in linked) else "", "ready": vis and not why, "detail": why})
    return out


JOB: dict = {"kind": None, "running": False, "steps": [], "started": None, "finished": None, "result": ""}


def _step(drone, status, text):
    for s in JOB["steps"]:
        if s["drone"] == drone:
            s.update(status=status, text=text, t=time.time())
            return
    JOB["steps"].append({"drone": drone, "status": status, "text": text, "t": time.time()})


def busy() -> bool:
    return bool(JOB["running"])


def _start(kind: str):
    JOB.update(kind=kind, running=True, steps=[], started=time.time(), finished=None, result="")


def _end(result: str):
    JOB.update(running=False, finished=time.time(), result=result)


async def flash_all(targets: list, audit, fw: dict):
    bdir = _resolve(mcfg().get("backup_dir", "../../../logs/runtime/fw_backups"))
    _start("flash")
    for d in targets:
        _step(d["name"], "waiting", d["ip"])
    done, failed = 0, 0
    try:
        for d in targets:
            name = d["name"]
            out_dir = bdir / name
            out_dir.mkdir(parents=True, exist_ok=True)
            _step(name, "running", "backing up the whole flash, then writing")
            p = await asyncio.create_subprocess_exec(
                sys.executable, "-u", str(FLASHER), "--ip", d["ip"], "write", fw["path"], "--backup-dir", str(out_dir),
                stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
            lines = []
            while True:
                line = await p.stdout.readline()
                if not line:
                    break
                t = line.decode(errors="replace").rstrip()
                lines.append(t)
                _step(name, "running", t[9:] if t[:2].isdigit() else t)
            await p.wait()
            log_txt = "\n".join(lines)
            (out_dir / f"flash_{time.strftime('%Y%m%d_%H%M%S')}.txt").write_text(log_txt + "\n")
            if "VERIFY program True" in log_txt and "FAILED" not in log_txt:
                done += 1
                _step(name, "ok", f"{fw['name']} written and verified; backup in {out_dir}. Unplug the battery once.")
                audit(f"Firmware {fw['name']} ({fw['sha256']}) flashed on {name} ({d['ip']})")
            else:
                failed += 1
                bad = next((x for x in reversed(lines) if "FAILED" in x), lines[-1] if lines else "no output")
                _step(name, "failed", bad)
                audit(f"Firmware flash FAILED on {name} ({d['ip']}): {bad}", "error")
    except asyncio.CancelledError:
        _end("cancelled")
        raise
    _end(f"{done} flashed, {failed} failed")


def _calibrate_sync(ip: str, kind: str) -> dict:
    m = Msp(ip)
    try:
        v0 = m.volts()
        before = imu_mean(m)
        if kind == "acc":
            m.send(msp(MSP_ACC_CALIBRATION))
            time.sleep(4.0)
        else:
            for _ in range(40):
                m.send(rc(RC_GYRO_CAL))
                time.sleep(0.05)
            for _ in range(80):
                m.send(rc(RC_IDLE))
                time.sleep(0.05)
        m.buf = b""
        after = imu_mean(m)
        return {"volts": v0, "before": before, "after": after}
    finally:
        m.close()


async def calibrate(d: dict, kind: str, audit):
    label = {"acc": "Accelerometer", "gyro": "Gyro"}[kind]
    _start(kind)
    _step(d["name"], "running", f"{label} calibration: keep the drone flat and still")
    try:
        r = await asyncio.to_thread(_calibrate_sync, d["ip"], kind)
    except Exception as e:
        _step(d["name"], "failed", f"{label} calibration failed: {e}")
        audit(f"{label} calibration FAILED on {d['name']}: {e}", "error")
        _end("failed")
        return
    a = r["after"] or {}
    if kind == "acc":
        x, y, z = a.get("acc", [None] * 3)
        text = f"done. Accelerometer now x {x}, y {y}, z {z} ( flat: x, y near 0 )"
    else:
        g = a.get("gyro", [None] * 3)
        text = f"done. Gyro at rest now {g[0]}, {g[1]}, {g[2]} ( near 0 )"
    if r["volts"] is not None:
        text += f". Battery {r['volts']} V"
    _step(d["name"], "ok", text)
    audit(f"{label} calibration on {d['name']} ({d['ip']}): before {r['before']}, after {r['after']}, battery {r['volts']} V")
    _end("done")
