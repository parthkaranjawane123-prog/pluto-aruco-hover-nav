import json
import math
import queue
import re
import threading
import time
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rosidl_runtime_py.utilities import get_message as _get_message
from .coord_label import draw_label
import sys


def get_message(type_name):
    try:
        return _get_message(type_name)
    except Exception as e:
        sys.exit(
            f"\n[bridge] Cannot load ROS message type '{type_name}'  ({e!r})\n"
            "  -> The type name in config/fleet.yaml / camera.yaml is wrong, or the package that defines it is not sourced.\n"
            "  Find the real type with:   ros2 topic info /drone/control_state\n"
            "  and source the workspace that contains it:   source ~/<your_ws>/install/setup.bash\n")
from websockets.sync.client import connect

from ..config import config

DRONES = config.drones_for(os.environ.get("PLUTO_GCS_ROLE", "real"), int(os.environ.get("PLUTO_GCS_DRONES", "0")) or None)

BACKEND_WS = os.environ.get("PLUTO_GCS_WS", "ws://127.0.0.1:8000/ws/bridge")
OUT: "queue.Queue" = queue.Queue(maxsize=400)


def put(item):
    try:
        OUT.put_nowait(item)
    except queue.Full:
        try:
            OUT.get_nowait()
            OUT.put_nowait(item)
        except Exception:
            pass


_IDX = re.compile(r"^(\w+)\[(\d+)\]$")


def dig(obj, path):
    if not path:
        return None
    try:
        for part in path.split("."):
            m = _IDX.match(part)
            if m:
                obj = getattr(obj, m.group(1))[int(m.group(2))]
            else:
                obj = getattr(obj, part)
        return obj
    except Exception:
        return None


def quat_yaw_deg(q):
    siny = 2 * (q.w * q.z + q.x * q.y)
    cosy = 1 - 2 * (q.y * q.y + q.z * q.z)
    if abs(q.x) + abs(q.y) + abs(q.z) + abs(q.w - 1) < 1e-6:
        return None
    return math.degrees(math.atan2(siny, cosy))


def num(v):
    if v is None:
        return None
    v = float(v)
    return v if math.isfinite(v) else None


def parse_localization(msg, loc_cfg):
    out = []
    for i, p in enumerate(msg.poses):
        out.append((i, p.position.x, p.position.y, p.position.z, quat_yaw_deg(p.orientation), "index"))
    return out


def to_arena(x, y, z, loc):
    s = loc.get("scale", 1.0)
    if loc.get("swap_xy"):
        x, y = y, x
    if loc.get("invert_x"):
        x = -x
    if loc.get("invert_y"):
        y = -y
    if loc.get("invert_z"):
        z = -z
    ox, oy, oz = loc.get("offset", [0, 0, 0])
    return x * s + ox, y * s + oy, z * s + oz


class Bridge(Node):
    def __init__(self):
        super().__init__("pluto_gcs_bridge")
        self.role = os.environ.get("PLUTO_GCS_ROLE", "real")
        fleet, cam = config.fleet, config.camera_for("gazebo" if self.role == "gazebo" else "real")
        cs = fleet["ros"]["control_state"]
        self.cs_fields = cs["fields"]
        self.cs_scale = cs.get("target_scale", 1.0)
        self.mode_names = cs.get("mode_names")
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)
        self._subs = []

        CsType = get_message(cs["msg_type"])
        for d in DRONES:
            self._subs.append(self.create_subscription(
                CsType, d["control_state_topic"], lambda m, did=d["id"]: self.on_control(did, m), qos))
            self.get_logger().info(f"drone {d['id']}: {d['control_state_topic']}")

        if self.role != "gazebo" and config.gcs.get("elq", {}).get("enabled"):
            S = get_message("std_msgs/msg/String")
            self._last_bat = {}
            self._str_pubs = {t: self.create_publisher(S, t, 10)
                              for t in [f"/{d['name']}/elq/cmd" for d in DRONES] + ["/swarm/gcs/ctl"]}
            for d in DRONES:
                self._subs.append(self.create_subscription(
                    S, f"/{d['name']}/elq/status", lambda m, did=d["id"]: self.on_elq_status(did, m), qos))

        loc = cam["localization"]
        self.loc = loc
        self.by_index = {d["pose_index"]: d["id"] for d in DRONES if "pose_index" in d}
        self.by_tag = {d["tag_id"]: d["id"] for d in DRONES if d.get("tag_id") is not None}
        PoseType = get_message(loc["msg_type"])
        for d in DRONES:
            if d.get("pose_topic"):
                self._subs.append(self.create_subscription(
                    PoseType, d["pose_topic"], lambda m, did=d["id"]: self.on_pose_single(did, m), qos))
                self.get_logger().info(f"drone {d['id']}: pose {d['pose_topic']}")
        if any(not d.get("pose_topic") for d in DRONES):
            self._subs.append(self.create_subscription(PoseType, loc["topic"], self.on_pose, qos))

        im = cam["image"]
        self.img_cfg = im
        self.last_img = 0.0
        self.img_type = im["msg_type"]
        self._subs.append(self.create_subscription(get_message(im["msg_type"]), im["topic"], self.on_image, qos))

        ms = fleet["ros"]["mission"]
        self._subs.append(self.create_subscription(get_message(ms["msg_type"]), ms["topic"], self.on_mission, 10))

        self.estop_pub = None
        es = config.gcs.get("estop", {})
        if es.get("enabled"):
            self.estop_pub = self.create_publisher(get_message(es["msg_type"]), es["topic"], 10)
            self.estop_msg_type = get_message(es["msg_type"])

        self.cmd_pub = None
        cc = config.gcs.get("commands", {})
        if self.role == "gazebo":
            self.create_subscription(get_message("std_msgs/msg/String"), cc.get("ack_topic", "/gcs/command_ack"),
                                     self.on_command_ack, 10)
        if cc.get("enabled") or self.role == "gazebo":
            self.cmd_type = get_message(cc["msg_type"])
            self.cmd_pub = self.create_publisher(self.cmd_type, cc["topic"], 10)

        self.proj = cam.get("projection") or {}
        self.poses = {}
        self.raw = {}
        self.K = None
        if self.proj.get("mode") == "camera_info":
            self._subs.append(self.create_subscription(get_message("sensor_msgs/msg/CameraInfo"), self.proj["info_topic"],
                                                       self.on_info, qos))
        self.est_h = {}

        self.create_timer(1.0, lambda: put(json.dumps({
            "type": "bridge_info", "source": "gazebo" if self.role == "gazebo" else "ros2", "domain": os.environ.get("ROS_DOMAIN_ID", "0"),
            "node": self.get_name()})))

    def on_control(self, did, msg):
        f = self.cs_fields
        sc = self.cs_scale
        if self.role == "gazebo":
            h = num(getattr(msg, "est_h_m", None))
            if h is not None:
                self.est_h[did] = h
        out = {"type": "control_state", "drone": did,
               "armed": None if dig(msg, f.get("armed")) is None else bool(dig(msg, f["armed"])),
               "flying": None if dig(msg, f.get("flying")) is None else bool(dig(msg, f["flying"])),
               "mode": self._mode(dig(msg, f.get("mode"))),
               "failsafe": None if dig(msg, f.get("failsafe")) is None else bool(dig(msg, f["failsafe"]))}
        b = num(dig(msg, f.get("battery")))
        if b is not None:
            out["battery_v" if f.get("battery_unit", "volts") == "volts" else "battery_pct"] = b
        tx, ty, tz = (num(dig(msg, f.get(k))) for k in ("target_x", "target_y", "target_z"))
        if tx is not None and ty is not None:
            out["target"] = {"x": tx * sc, "y": ty * sc, "z": (tz or 0.0) * sc}
        ex, ey, ez = (num(dig(msg, f.get(k))) for k in ("error_x", "error_y", "error_z"))
        if ex is not None:
            out["error"] = {"x": ex * sc, "y": (ey or 0) * sc, "z": (ez or 0) * sc}
        r, p, y = (num(dig(msg, f.get(k))) for k in ("roll", "pitch", "yaw"))
        if any(v is not None for v in (r, p, y)):
            out["rpy"] = {"roll": r, "pitch": p, "yaw": y}
        put(json.dumps(out))

    def _mode(self, v):
        if v is not None and self.mode_names:
            try:
                return self.mode_names[int(v)]
            except (ValueError, IndexError):
                pass
        return v

    def on_pose_single(self, did, msg):
        try:
            if not msg.poses:
                return
            p = msg.poses[0]
            ax, ay, az = to_arena(p.position.x, p.position.y, p.position.z, self.loc)
            self.raw[did] = (p.position.x, p.position.y, p.position.z, time.time())
            if self.role == "gazebo":
                az = self.est_h.get(did, 0.0)
            self.poses[did] = (ax, ay, az, time.time())
            put(json.dumps({"type": "pose", "drone": did, "x": ax, "y": ay, "z": az,
                            "yaw": quat_yaw_deg(p.orientation)}))
        except Exception as e:
            self.get_logger().warn(f"pose parse failed: {e!r}", throttle_duration_sec=5)

    def on_pose(self, msg):
        try:
            for ident, x, y, z, yaw, key in parse_localization(msg, self.loc):
                did = (self.by_index if key == "index" else self.by_tag).get(ident)
                if did is None:
                    continue
                ax, ay, az = to_arena(x, y, z, self.loc)
                self.poses[did] = (ax, ay, az, time.time())
                put(json.dumps({"type": "pose", "drone": did, "x": ax, "y": ay, "z": az, "yaw": yaw}))
        except Exception as e:
            self.get_logger().warn(f"pose parse failed: {e!r}", throttle_duration_sec=5)

    def on_elq_status(self, did, msg):
        try:
            v = json.loads(msg.data).get("vbat")
        except ValueError:
            return
        now = time.time()
        if v is not None and now - self._last_bat.get(did, 0) > 0.5:
            self._last_bat[did] = now
            put(json.dumps({"type": "battery", "drone": did, "battery_v": float(v)}))

    def on_info(self, msg):
        self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5], msg.width, msg.height)

    def on_image_fast(self, msg, cv2, np):
        enc = msg.encoding
        ch = {"rgb8": 3, "bgr8": 3, "mono8": 1}.get(enc)
        raw = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
        out_w = int(self.img_cfg.get("width", 1280))
        rot = self.img_cfg.get("rotate")
        long_side, short_side = (out_w, int(round(out_w * min(msg.width, msg.height) / max(msg.width, msg.height))))
        tw, th = (short_side, long_side) if (rot and msg.height > msg.width) else (out_w, int(round(out_w * msg.height / msg.width)))
        s = tw / msg.width
        img = cv2.resize(raw, (tw, th), interpolation=cv2.INTER_AREA)
        if enc == "rgb8":
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        elif enc == "mono8":
            img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        W, H = tw, th
        if rot == "ccw":
            img = cv2.rotate(img, cv2.ROTATE_90_COUNTERCLOCKWISE)
        elif rot == "cw":
            img = cv2.rotate(img, cv2.ROTATE_90_CLOCKWISE)
        if self.K and self.proj.get("overlay", True):
            fx, fy, cx, cy, kw, kh = self.K
            ks = msg.width / kw if kw else 1.0
            now = time.time()
            for k, d in enumerate(sorted(DRONES, key=lambda d: d["id"])):
                r = self.raw.get(d["id"])
                if not r or now - r[3] > 0.5 or r[2] <= 0:
                    continue
                u = (fx * r[0] / r[2] + cx) * ks * s
                v = (fy * r[1] / r[2] + cy) * ks * s
                if rot == "ccw":
                    u, v = v, W - 1 - u
                elif rot == "cw":
                    u, v = H - 1 - v, u
                u, v = int(u), int(v)
                col = tuple(int(d.get("color", "#a6d47e")[i:i + 2], 16) for i in (5, 3, 1))
                cv2.circle(img, (u, v), 18, col, 2, cv2.LINE_AA)
                a = self.poses.get(d["id"])
                if a:
                    draw_label(cv2, img, u, v, 18, d.get("name", f"P{d['id']}"), a[0], a[1], a[2], col, below=(k % 2 == 1), scale=1.3)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.img_cfg.get("jpeg_quality", 70)])
        if ok:
            put(buf.tobytes())

    def on_image(self, msg):
        now = time.time()
        if now - self.last_img < 1.0 / max(1, self.img_cfg.get("max_fps", 15)):
            return
        self.last_img = now
        try:
            if self.proj.get("mode") == "camera_info" and not self.img_type.endswith("CompressedImage"):
                import cv2
                import numpy as np
                return self.on_image_fast(msg, cv2, np)
            if self.img_type.endswith("CompressedImage") and "jpeg" in msg.format.lower():
                put(bytes(msg.data))
                return
            import cv2
            import numpy as np
            if self.img_type.endswith("CompressedImage"):
                img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
            else:
                enc = msg.encoding
                ch = {"rgb8": 3, "bgr8": 3, "mono8": 1, "rgba8": 4, "bgra8": 4}.get(enc)
                if ch is None:
                    raise ValueError(f"unsupported image encoding {enc}")
                raw = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
                img = raw[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
                if enc == "rgb8":
                    img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                elif enc == "rgba8":
                    img = cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
                elif enc == "bgra8":
                    img = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
            if self.proj.get("overlay"):
                try:
                    self.draw_coords(img, cv2)
                except Exception as e:
                    self.get_logger().warn(f"coordinate overlay failed: {e!r}", throttle_duration_sec=10)
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.img_cfg.get("jpeg_quality", 70)])
            if ok:
                put(buf.tobytes())
        except Exception as e:
            self.get_logger().warn(f"image convert failed: {e!r}", throttle_duration_sec=5)

    def draw_coords(self, img, cv2):
        h_img, w_img = img.shape[:2]
        cam_h = float(self.proj.get("height_m", 4.0))
        f = (w_img / 2) / math.tan(math.radians(float(self.proj.get("hfov_deg", 60))) / 2)
        scale = max(0.5, w_img / 1280)
        now = time.time()
        seen = sorted((d for d in DRONES if d["id"] in self.poses), key=lambda d: self.poses[d["id"]][0])
        for k, d in enumerate(seen):
            p = self.poses.get(d["id"])
            if not p or now - p[3] > 0.5 or cam_h - p[2] <= 0.1:
                continue
            x, y, z, _ = p
            u = int(w_img / 2 + f * x / (cam_h - z))
            v = int(h_img / 2 + f * y / (cam_h - z))
            col = tuple(int(d.get("color", "#a6d47e")[i:i + 2], 16) for i in (5, 3, 1))
            r = int(26 * scale)
            cv2.rectangle(img, (u - r, v - r), (u + r, v + r), (126, 212, 166), max(2, int(2 * scale)))
            draw_label(cv2, img, u, v, r, f"P{d['id']}", x, y, z, col, below=(k % 2 == 1), scale=scale * 1.3)

    def on_command_ack(self, msg):
        try:
            a = json.loads(msg.data)
            put(json.dumps({"type": "command_ack", "id": a.get("id"), "ok": bool(a.get("ok")), "detail": a.get("detail", "")}))
        except Exception as e:
            self.get_logger().warn(f"command ack not JSON: {e!r}", throttle_duration_sec=5)

    def on_mission(self, msg):
        try:
            data = json.loads(msg.data)
            data["type"] = "mission"
            put(json.dumps(data))
        except Exception as e:
            self.get_logger().warn(f"mission JSON invalid: {e!r}", throttle_duration_sec=5)

    def send_estop(self, scope):
        if not self.estop_pub:
            return False, "E-stop publisher disabled in fleet.yaml"
        m = self.estop_msg_type()
        m.data = f"ESTOP:{scope}"
        self.estop_pub.publish(m)
        return True, f"published ESTOP:{scope} (no drone-side acknowledgement wired yet)"


    def ros_pub(self, msgs, gap):
        String = get_message("std_msgs/msg/String")
        if not hasattr(self, "_str_pubs"):
            self._str_pubs = {}
        try:
            for topic, text in msgs:
                if topic not in self._str_pubs:
                    self._str_pubs[topic] = self.create_publisher(String, topic, 10)
                    time.sleep(0.15)
                m = String()
                m.data = str(text)
                self._str_pubs[topic].publish(m)
                time.sleep(gap)
            return True, "published " + ", ".join(f"{t} {x}" for t, x in msgs)
        except Exception as e:
            return False, f"publish failed: {e!r}"

    def send_command(self, cmd):
        if not self.cmd_pub:
            return False, "Command publisher disabled in fleet.yaml ( gcs.commands.enabled )"
        m = self.cmd_type()
        m.data = json.dumps({k: cmd.get(k) for k in ("id", "action", "scope", "mission")})
        self.cmd_pub.publish(m)
        if self.role == "gazebo":
            return True, f"sent to the Gazebo swarm controller, waiting for its answer"
        return True, f"published {cmd.get('action')} for {cmd.get('scope')} ( no drone-side acknowledgement wired yet )"


def sender(node: Bridge):
    key = config.gcs.get("bridge_key", "")
    while rclpy.ok():
        try:
            with connect(f"{BACKEND_WS}?key={key}", max_size=None) as ws:
                node.get_logger().info(f"connected to backend {BACKEND_WS}")
                while rclpy.ok():
                    try:
                        item = OUT.get(timeout=0.05)
                        ws.send(item)
                    except queue.Empty:
                        pass
                    try:
                        cmd = json.loads(ws.recv(timeout=0.001))
                        if cmd.get("type") == "estop":
                            ok, detail = node.send_estop(cmd.get("scope", "all"))
                            ws.send(json.dumps({"type": "estop_ack", "ok": ok, "detail": detail}))
                        elif cmd.get("type") == "ros_pub":
                            ok, detail = node.ros_pub(cmd.get("msgs", []), float(cmd.get("gap", 0.05)))
                            ws.send(json.dumps({"type": "command_ack", "id": cmd.get("id"), "ok": ok, "detail": detail}))
                        elif cmd.get("type") == "command":
                            ok, detail = node.send_command(cmd)
                            ws.send(json.dumps({"type": "command_ack", "id": cmd.get("id"), "ok": ok, "detail": detail}))
                    except TimeoutError:
                        pass
        except Exception as e:
            node.get_logger().warn(f"backend link down ({e!r}); retrying in 2 s", throttle_duration_sec=10)
            time.sleep(2)


def main():
    rclpy.init()
    node = Bridge()
    threading.Thread(target=sender, args=(node,), daemon=True).start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
