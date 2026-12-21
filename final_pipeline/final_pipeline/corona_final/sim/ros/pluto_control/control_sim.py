#!/usr/bin/env python3
import math
import os
import socket
import statistics
import struct
import threading
import time
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Point, PoseArray, Vector3
from sensor_msgs.msg import BatteryState, Imu, MagneticField
from std_msgs.msg import Float32MultiArray, Int16MultiArray
from std_srvs.srv import Trigger
import yaml

from drona.msg import ControlState, PIDGains
from pid_controller import PID
from state_estimator import StateEstimator, CAMERA_LATENCY_S
from lqr import AxisLQR

LQR_ARGS = dict(k=0.034, tau=0.11, drag=0.05, u_delay=0.06, q=(400.0, 2500.0, 100.0, 1.0), r=0.00349,
                l_p=0.35, l_v=2.5, l_b=5.0)
LQR_SCALE = 0.30
LQR_ON_ABOVE_M = 0.15
LIFTOFF_THROTTLE = 1550
LIFTOFF_H = 0.03
HEADING_KP = 3.0

KP_X, KI_X, KD_X = 2.5, 0.1, 1.3
KP_Y, KI_Y, KD_Y = 2.5, 0.1, 1.3
KP_Z, KI_Z, KD_Z = 4.0, 0.8, 2.0
KP_YAW, KI_YAW, KD_YAW = 0.0, 0.0, 0.0

I_LIMIT_XY, I_ZONE_XY = 60.0, 40.0
I_LIMIT_Z, I_ZONE_Z = 80.0, 40.0

PITCH_SIGN = +1
ROLL_SIGN = +1
YAW_SIGN = +1

RC_MID = 1500
THROTTLE_HOVER = 1500
THROTTLE_MIN, THROTTLE_MAX = 1350, 1750
MAX_TILT_RC = 120
MAX_YAW_RC = 150
MAX_RC_STEP = 20

AUX3_MANUAL = 1000
MANUAL_HOVER_THROTTLE = 1500

AUX1, AUX2, AUX3 = 2000, 1500, 1500
AUX4_ARMED, AUX4_DISARMED = 1500, 1000

USE_YAW_COMPENSATION = True


SETPOINT_SPEED_XY = 0.10
SETPOINT_SPEED_Z = 0.10
MIN_CAMERA_CLEARANCE_M = 0.70

DRONE_IP, DRONE_PORT = '127.0.0.1', 12323
CONTROL_HZ = 40.0
TELEMETRY_DIVIDER = 2
ANALOG_DIVIDER = 20
ARM_POSE_MAX_AGE_S = 0.5
ARM_SAMPLES = 10
TAKEOFF_TIME_S = 1.0
POSE_LOST_HOLD_S = 0.35
POSE_LOST_LAND_S = 2.0
LAND_HEIGHT_M = 0.05
LAND_THROTTLE = 1420
LAND_TIMEOUT_S = 10.0
LOW_BATTERY_MV = 3500

GAIN_MAX = 100.0
GAIN_SOURCE_HOLD_S = 10.0
GAINS_FILE = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'tuned_gains.yaml')

MSP_RAW_IMU, MSP_MOTOR, MSP_ATTITUDE, MSP_ALTITUDE, MSP_ANALOG = 102, 104, 108, 109, 110
MSP_SET_RAW_RC, MSP_SET_COMMAND = 200, 217
CMD_TAKE_OFF, CMD_LAND = 1, 2
ACC_LSB_PER_G = 512.0
GYRO_LSB_PER_DPS = 16.4
G = 9.80665

DISARMED, ARMED, TAKEOFF, FLYING, LANDING = 0, 1, 2, 3, 4
STATE_NAMES = ['DISARMED', 'ARMED', 'TAKEOFF', 'FLYING', 'LANDING']

CONTROL_STATE_FIELDS = [
    'est_x_m', 'est_y_m', 'est_h_m',
    'tgt_x_m', 'tgt_y_m', 'tgt_h_m',
    'err_x_cm', 'err_y_cm', 'err_h_cm',
    'vel_x_mps', 'vel_y_mps', 'vel_h_mps',
    'pose_age_s', 'state', 'ground_cam_z_m',
    'raw_cam_x_m', 'raw_cam_y_m', 'raw_cam_z_m'
]


def msp_packet(cmd, payload=b''):
    body = bytes([len(payload), cmd]) + payload
    crc = 0
    for b in body:
        crc ^= b
    return b'$M<' + body + bytes([crc])


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def quat_from_rpy(r, p, y):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


class PlutoNode(Node):
    def __init__(self):
        super().__init__('pluto_node')

        self.state = DISARMED
        self.state_t = time.monotonic()
        self.rc = [RC_MID, RC_MID, 1000, RC_MID, AUX1, AUX2, AUX3, AUX4_DISARMED]
        self.pending_cmd = None
        self.tick = 0

        self.estimator = StateEstimator(warn=self.get_logger().warn)
        self.last_pose_t = 0.0
        self.raw = (0.0, 0.0, 0.0)
        self.recent_z = deque(maxlen=ARM_SAMPLES)
        self.ground_cam_z = None

        self.cmd_sp = None
        self.tgt = None
        self.tgt_v = [0.0, 0.0, 0.0]

        self.pid_x = PID(KP_X, KI_X, KD_X, I_LIMIT_XY, I_ZONE_XY)
        self.pid_y = PID(KP_Y, KI_Y, KD_Y, I_LIMIT_XY, I_ZONE_XY)
        self.pid_z = PID(KP_Z, KI_Z, KD_Z, I_LIMIT_Z, I_ZONE_Z)
        self.pid_yaw = PID(KP_YAW, KI_YAW, KD_YAW, 100.0, 1e9)
        self.lifted = False
        self.lqr = [AxisLQR(1.0 / CONTROL_HZ, u_lim=float(MAX_TILT_RC), **LQR_ARGS) for _ in range(2)]
        for ax in self.lqr:
            ax.set_scale(LQR_SCALE)
        self.gain_source = None
        self.gain_t = 0.0
        self.manual_throttle = False
        self.load_gains_file(self.declare_parameter('gains_file', GAINS_FILE).value)

        self.att = None
        self.heading_ref = None
        self.vbat_mv = None

        self.pub_imu = self.create_publisher(Imu, 'drone/imu', 10)
        self.pub_att = self.create_publisher(Vector3, 'drone/attitude', 10)
        self.pub_mag = self.create_publisher(MagneticField, 'drone/magnetometer', 10)
        self.pub_baro = self.create_publisher(Float32MultiArray, 'drone/barometer', 10)
        self.pub_bat = self.create_publisher(BatteryState, 'drone/battery', 10)
        self.pub_rc = self.create_publisher(Int16MultiArray, 'drone/rc', 10)
        self.pub_motor = self.create_publisher(Int16MultiArray, 'drone/motors', 10)
        self.pub_state = self.create_publisher(ControlState, 'drone/control_state', 10)

        self.create_subscription(PoseArray, 'apriltag/poses', self.on_pose, 10)
        self.create_subscription(Point, 'drone/setpoint', self.on_setpoint, 10)
        self.create_subscription(PIDGains, 'drone/pid_gains', self.on_gains, 10)
        self.create_service(Trigger, 'drone/arm', self.srv_arm)
        self.create_service(Trigger, 'drone/disarm', self.srv_disarm)

        self.ip = self.declare_parameter('ip', DRONE_IP).value
        self.port = int(self.declare_parameter('port', DRONE_PORT).value)
        self.sock = None
        self.sock_lock = threading.Lock()
        self.rx_thread = threading.Thread(target=self.rx_loop, daemon=True)
        self.rx_thread.start()

        self.last_tick_t = time.monotonic()
        self.create_timer(1.0 / CONTROL_HZ, self.control_tick)
        self.get_logger().info(f'pluto_node up. Drone {self.ip}:{self.port}, pose from '
            f'{self.get_namespace().rstrip("/")}/apriltag/poses')

    def set_state(self, s):
        if s != self.state:
            self.get_logger().info(f'STATE {STATE_NAMES[self.state]} -> {STATE_NAMES[s]}')
        self.state = s
        self.state_t = time.monotonic()

    def pose_age(self, now=None):
        return (now or time.monotonic()) - self.last_pose_t if self.last_pose_t else 1e9

    def estimate(self, now):
        return self.estimator.estimate(now)

    def cam_z_to_height(self, z):
        return self.ground_cam_z - z

    def on_pose(self, msg: PoseArray):
        if not msg.poses:
            return
        points = [(q.position.x, q.position.y, q.position.z) for q in msg.poses]
        raw, accepted = self.estimator.update(points, time.monotonic())
        if raw is None:
            return
        self.raw = raw
        if not accepted:
            return
        self.recent_z.append(raw[2])
        self.last_pose_t = time.monotonic()
        if self.state == FLYING:
            for k in (0, 1):
                self.lqr[k].measure(self.last_pose_t, self.last_pose_t - CAMERA_LATENCY_S, raw[k])

    def srv_arm(self, req, res):
        if self.sock is None:
            res.success, res.message = False, 'Not connected to drone'
            return res
        if self.pose_age() > ARM_POSE_MAX_AGE_S or len(self.recent_z) < ARM_SAMPLES // 2:
            res.success, res.message = False, 'No fresh apriltag/poses - drone must be visible to arm'
            return res
        self.ground_cam_z = statistics.median(self.recent_z)
        self.heading_ref = self.att[2] if self.att else None
        for p in (self.pid_x, self.pid_y, self.pid_z, self.pid_yaw):
            p.reset()
        for ax in self.lqr:
            ax.b = 0.0
            ax.reset()
        self.lifted = False
        self.cmd_sp, self.tgt = None, None
        self.rc = [RC_MID, RC_MID, 1000, RC_MID, AUX1, AUX2, AUX3, AUX4_ARMED]
        self.set_state(ARMED)
        res.success = True
        res.message = (f'Armed. Camera->drone distance on ground = {self.ground_cam_z:.3f} m. '
                       f'Max height allowed = {self.ground_cam_z - MIN_CAMERA_CLEARANCE_M:.2f} m')
        self.get_logger().info(res.message)
        return res

    def srv_disarm(self, req, res):
        self.disarm('disarm service')
        res.success, res.message = True, 'Disarmed (motors stopped)'
        return res

    def disarm(self, why):
        self.rc = [RC_MID, RC_MID, 1000, RC_MID, AUX1, AUX2, AUX3, AUX4_DISARMED]
        self.cmd_sp, self.tgt = None, None
        self.set_state(DISARMED)
        self.get_logger().warn(f'DISARM ({why})')

    def land(self, why):
        if self.state in (TAKEOFF, FLYING):
            self.pending_cmd = CMD_LAND
            self.set_state(LANDING)
            self.get_logger().warn(f'LAND ({why})')

    def on_setpoint(self, msg: Point):
        if self.state == DISARMED:
            self.get_logger().warn('Setpoint ignored: arm first')
            return
        if self.state == LANDING:
            self.get_logger().warn('Setpoint ignored: landing')
            return
        if msg.z <= LAND_HEIGHT_M:
            if self.state == ARMED:
                self.disarm('setpoint z<=0 while on ground')
            else:
                self.land('setpoint z <= 0')
            return
        h_max = self.ground_cam_z - MIN_CAMERA_CLEARANCE_M
        h = clamp(msg.z, 0.0, h_max)
        if h != msg.z:
            self.get_logger().warn(f'Height {msg.z:.2f} m clamped to {h:.2f} m (camera clearance)')
        self.cmd_sp = (msg.x, msg.y, h)
        self.get_logger().info(
            f'Setpoint x={msg.x:.2f} y={msg.y:.2f} height={h:.2f} m  ->  camera z target = '
            f'{self.ground_cam_z - h:.2f} m (ground cam z {self.ground_cam_z:.2f})',
            throttle_duration_sec=1.0)
        if self.state == ARMED:
            self.rc[2] = THROTTLE_HOVER
            self.pending_cmd = CMD_TAKE_OFF
            self.set_state(TAKEOFF)

    def gains_ok(self, gains):
        return all(math.isfinite(k) and 0.0 <= k <= GAIN_MAX for g in gains for k in g)

    def apply_gains(self, gains):
        for pid, (kp, ki, kd) in zip((self.pid_x, self.pid_y, self.pid_z, self.pid_yaw), gains):
            pid.set_gains(kp, ki, kd)

    def load_gains_file(self, path):
        if not os.path.isfile(path):
            self.get_logger().info(f'No {path}: using the built-in KP_/KI_/KD_ gains')
            return
        try:
            with open(path) as f:
                d = yaml.safe_load(f)
            gains = [tuple(float(d[a][k]) for k in ('kp', 'ki', 'kd')) for a in ('x', 'y', 'z', 'yaw')]
        except Exception as e:
            self.get_logger().error(f'Cannot read {path} ({e}): using the built-in gains')
            return
        if not self.gains_ok(gains):
            self.get_logger().error(f'{path}: each gain must be 0..{GAIN_MAX}; using the built-in gains')
            return
        self.apply_gains(gains)
        self.get_logger().info(f'Gains from {path}: X={gains[0]} Y={gains[1]} Z={gains[2]} YAW={gains[3]}')

    def on_gains(self, msg: PIDGains):
        gains = [(msg.kp_x, msg.ki_x, msg.kd_x), (msg.kp_y, msg.ki_y, msg.kd_y),
                 (msg.kp_z, msg.ki_z, msg.kd_z), (msg.kp_yaw, msg.ki_yaw, msg.kd_yaw)]
        if msg.source not in (PIDGains.SOURCE_GUI, PIDGains.SOURCE_AUTO_TUNING):
            self.get_logger().warn(f'PID gains ignored: unknown source "{msg.source}"')
            return
        if not self.gains_ok(gains):
            self.get_logger().warn(f'PID gains from {msg.source} ignored: each must be 0..{GAIN_MAX}')
            return
        now = time.monotonic()
        if (msg.source != self.gain_source and self.gain_source is not None and
                self.state != DISARMED and now - self.gain_t < GAIN_SOURCE_HOLD_S):
            self.get_logger().warn(f'PID gains from {msg.source} ignored: {self.gain_source} is active',
                                   throttle_duration_sec=2.0)
            return
        self.apply_gains(gains)
        self.gain_source, self.gain_t = msg.source, now
        self.get_logger().info(f'PID gains from {msg.source}: X={gains[0]} Y={gains[1]} '
                               f'Z={gains[2]} YAW={gains[3]}')

    def ramp_target(self, dt):
        speeds = (SETPOINT_SPEED_XY, SETPOINT_SPEED_XY, SETPOINT_SPEED_Z)
        dxy = math.hypot(self.cmd_sp[0] - self.tgt[0], self.cmd_sp[1] - self.tgt[1])
        for i in range(3):
            d = self.cmd_sp[i] - self.tgt[i]
            if i < 2:
                step = SETPOINT_SPEED_XY * dt
                frac = 1.0 if dxy <= step else step / dxy
                mv = d * frac
            else:
                mv = clamp(d, -speeds[2] * dt, speeds[2] * dt)
            self.tgt[i] += mv
            self.tgt_v[i] = mv / dt if dt > 0 else 0.0

    def fly(self, now, dt):
        est = self.estimate(now)
        age = self.pose_age(now)
        if est is None or age > POSE_LOST_LAND_S:
            self.land(f'camera pose lost for {age:.1f} s')
            return None
        x, y, z, vx, vy, vz = est
        h, vh = self.cam_z_to_height(z), -vz

        if self.tgt is None:
            self.tgt = [x, y, h]
            for p in (self.pid_x, self.pid_y, self.pid_z):
                p.reset()
        self.ramp_target(dt)

        ex, ey, eh = (self.tgt[0] - x) * 100, (self.tgt[1] - y) * 100, (self.tgt[2] - h) * 100
        dex = (self.tgt_v[0] - vx) * 100
        dey = (self.tgt_v[1] - vy) * 100
        deh = (self.tgt_v[2] - vh) * 100

        if age > POSE_LOST_HOLD_S:
            self.get_logger().warn(f'Camera stale {age:.2f}s - holding level', throttle_duration_sec=0.5)
            self.manual_throttle = False
            return [RC_MID, RC_MID, THROTTLE_HOVER, RC_MID], (ex, ey, eh, x, y, h, vx, vy, vh)

        if not self.lifted:
            if h < LIFTOFF_H:
                self.tgt[2] = max(h, 0.0)
                self.manual_throttle = True
                return [RC_MID, RC_MID, LIFTOFF_THROTTLE, RC_MID], (ex, ey, eh, x, y, h, vx, vy, vh)
            self.lifted = True
            self.tgt[2] = h
            self.pid_z.reset()
            self.get_logger().info(f'lift-off at {h:.2f} m: height PID on')

        u = []
        for k in (0, 1):
            if h < LQR_ON_ABOVE_M:
                self.lqr[k].b = 0.0
                self.lqr[k].reset()
                u.append(0.0)
                continue
            if not self.lqr[k].started:
                self.lqr[k].measure(now, now, (x, y)[k])
            u.append(self.lqr[k].step(now, self.tgt[k], self.tgt_v[k], 0.0, integrate=self.tgt_v[k] == 0.0))
        ux, uy = u
        if USE_YAW_COMPENSATION and self.att and self.heading_ref is not None:
            psi = math.radians(wrap_deg(self.att[2] - self.heading_ref))
            c, s = math.cos(psi), math.sin(psi)
            ux, uy = c * ux + s * uy, -s * ux + c * uy
        uz = self.pid_z.step(eh, deh, dt, integrate=self.tgt_v[2] == 0.0)
        uyaw = 0.0
        if self.att and self.heading_ref is not None:
            uyaw = HEADING_KP * wrap_deg(self.heading_ref - self.att[2])

        pitch = RC_MID + clamp(PITCH_SIGN * ux, -MAX_TILT_RC, MAX_TILT_RC)
        roll = RC_MID + clamp(ROLL_SIGN * uy, -MAX_TILT_RC, MAX_TILT_RC)
        thr = clamp(MANUAL_HOVER_THROTTLE + uz, THROTTLE_MIN, THROTTLE_MAX)
        self.manual_throttle = True
        yaw = RC_MID + clamp(YAW_SIGN * uyaw, -MAX_YAW_RC, MAX_YAW_RC)
        return [roll, pitch, thr, yaw], (ex, ey, eh, x, y, h, vx, vy, vh)

    def control_tick(self):
        now = time.monotonic()
        dt = clamp(now - self.last_tick_t, 1e-3, 0.2)
        self.last_tick_t = now
        self.tick += 1
        dbg = None
        in_state = now - self.state_t

        if self.state == TAKEOFF:
            self.rc[0:4] = [RC_MID, RC_MID, 1000, RC_MID]
            if in_state > TAKEOFF_TIME_S:
                self.set_state(FLYING)

        elif self.state == FLYING:
            out = self.fly(now, dt)
            if out is not None:
                target, dbg = out
                for i in range(4):
                    d = clamp(target[i] - self.rc[i], -MAX_RC_STEP, MAX_RC_STEP)
                    self.rc[i] = int(round(self.rc[i] + d))

        if self.state == LANDING:
            in_state = now - self.state_t
            self.rc[0:4] = [RC_MID, RC_MID, LAND_THROTTLE, RC_MID]
            est = self.estimate(now)
            on_ground = (est is not None and self.ground_cam_z is not None and
                         self.cam_z_to_height(est[2]) < 0.08 and in_state > 2.0)
            if on_ground or in_state > LAND_TIMEOUT_S:
                self.disarm('landed' if on_ground else 'land timeout')

        manual = self.state == FLYING and self.manual_throttle
        self.rc[6] = AUX3_MANUAL if manual else AUX3
        if not manual:
            self.manual_throttle = False
        self.send_tick()
        self.publish_state(now, dbg)

    def send_tick(self):
        rc = [int(clamp(v, 900, 2100)) for v in self.rc]
        data = msp_packet(MSP_SET_RAW_RC, struct.pack('<8H', *rc))
        if self.pending_cmd is not None:
            data += msp_packet(MSP_SET_COMMAND, struct.pack('<H', self.pending_cmd))
            self.pending_cmd = None
        if self.tick % TELEMETRY_DIVIDER == 0:
            for m in (MSP_ATTITUDE, MSP_RAW_IMU, MSP_ALTITUDE, MSP_MOTOR):
                data += msp_packet(m)
        if self.tick % ANALOG_DIVIDER == 0:
            data += msp_packet(MSP_ANALOG)
        with self.sock_lock:
            if self.sock is None:
                return
            try:
                self.sock.sendall(data)
            except OSError as e:
                self.get_logger().error(f'send failed: {e}')
                self._drop()
        try:
            self.pub_rc.publish(Int16MultiArray(data=rc))
        except Exception:
            pass

    def _drop(self):
        try:
            self.sock.close()
        except (OSError, AttributeError):
            pass
        self.sock = None
        if self.state != DISARMED:
            self.rc = [RC_MID, RC_MID, 1000, RC_MID, AUX1, AUX2, AUX3, AUX4_DISARMED]
            self.state = DISARMED

    def rx_loop(self):
        buf = bytearray()
        while rclpy.ok():
            if self.sock is None:
                try:
                    s = socket.create_connection((self.ip, self.port), timeout=2.0)
                    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    s.settimeout(0.5)
                    with self.sock_lock:
                        self.sock = s
                    buf.clear()
                    self.get_logger().info(f'Connected to drone {self.ip}:{self.port}')
                except OSError as e:
                    self.get_logger().warn(f'connect failed: {e}', throttle_duration_sec=5.0)
                    time.sleep(1.0)
                    continue
            try:
                chunk = self.sock.recv(2048)
            except socket.timeout:
                continue
            except (OSError, AttributeError):
                with self.sock_lock:
                    self._drop()
                continue
            if not chunk:
                self.get_logger().error('Drone closed the connection')
                with self.sock_lock:
                    self._drop()
                continue
            buf += chunk
            while True:
                i = buf.find(b'$M')
                if i < 0 or len(buf) < i + 6:
                    if i < 0:
                        buf.clear()
                    break
                del buf[:i]
                if buf[2] not in (ord('>'), ord('!')):
                    del buf[:2]
                    continue
                size, cmd = buf[3], buf[4]
                if len(buf) < 6 + size:
                    break
                crc = 0
                for b in buf[3:5 + size]:
                    crc ^= b
                ok = crc == buf[5 + size] and buf[2] == ord('>')
                payload = bytes(buf[5:5 + size])
                del buf[:6 + size]
                if ok:
                    try:
                        self.parse(cmd, payload)
                    except Exception:
                        pass

    def parse(self, cmd, p):
        stamp = self.get_clock().now().to_msg()
        if cmd == MSP_ATTITUDE and len(p) >= 6:
            r, pt, hd = struct.unpack('<hhh', p[:6])
            self.att = (r / 10.0, pt / 10.0, float(hd))
            self.pub_att.publish(Vector3(x=self.att[0], y=self.att[1], z=self.att[2]))

        elif cmd == MSP_RAW_IMU and len(p) >= 18:
            v = struct.unpack('<9h', p[:18])
            m = Imu()
            m.header.stamp, m.header.frame_id = stamp, 'pluto'
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = \
                [a / ACC_LSB_PER_G * G for a in v[0:3]]
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = \
                [math.radians(g / GYRO_LSB_PER_DPS) for g in v[3:6]]
            if self.att:
                w, x, y, z = quat_from_rpy(*[math.radians(a) for a in self.att])
                m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z = w, x, y, z
            else:
                m.orientation_covariance[0] = -1.0
            self.pub_imu.publish(m)
            if self.att:
                self.estimator.update_accel(m.linear_acceleration.z, self.att[0], self.att[1], time.monotonic())
            mag = MagneticField()
            mag.header.stamp, mag.header.frame_id = stamp, 'pluto'
            mag.magnetic_field.x, mag.magnetic_field.y, mag.magnetic_field.z = [float(a) for a in v[6:9]]
            self.pub_mag.publish(mag)

        elif cmd == MSP_ALTITUDE and len(p) >= 6:
            alt_cm, vario = struct.unpack('<ih', p[:6])
            self.pub_baro.publish(Float32MultiArray(data=[alt_cm / 100.0, vario / 100.0]))

        elif cmd == MSP_MOTOR and len(p) >= 8:
            self.pub_motor.publish(Int16MultiArray(data=list(struct.unpack('<4H', p[:8]))))

        elif cmd == MSP_ANALOG and len(p) >= 10:
            vbat_mv, ma, mah_used, mah_left, soc, warn = struct.unpack('<HHHHBB', p[:10])
            self.vbat_mv = vbat_mv
            b = BatteryState()
            b.header.stamp = stamp
            b.voltage = vbat_mv / 1000.0
            b.current = -ma / 1000.0
            b.charge = mah_left / 1000.0
            b.percentage = soc / 100.0
            b.present = True
            self.pub_bat.publish(b)
            if vbat_mv and vbat_mv < LOW_BATTERY_MV:
                self.get_logger().warn(f'LOW BATTERY {vbat_mv} mV', throttle_duration_sec=5.0)

    def publish_state(self, now, dbg):
        nan = float('nan')
        if dbg is None:
            est = self.estimate(now)
            if est is not None and self.ground_cam_z is not None:
                x, y, z, vx, vy, vz = est
                dbg = (nan, nan, nan, x, y, self.cam_z_to_height(z), vx, vy, -vz)
            else:
                dbg = (nan,) * 9
        ex, ey, eh, x, y, h, vx, vy, vh = dbg
        tgt = self.tgt or self.cmd_sp or (nan, nan, nan)
        data = [x, y, h, tgt[0], tgt[1], tgt[2], ex, ey, eh, vx, vy, vh,
                min(self.pose_age(now), 99.0), float(self.state),
                self.ground_cam_z if self.ground_cam_z is not None else nan, *self.raw]
        m = ControlState()
        m.header.stamp = self.get_clock().now().to_msg()
        for name, d in zip(CONTROL_STATE_FIELDS, data):
            if name != 'state':
                setattr(m, name, float(d))
        m.state = self.state
        self.pub_state.publish(m)

    def shutdown(self):
        rc = [RC_MID, RC_MID, 1000, RC_MID, AUX1, AUX2, AUX3, AUX4_DISARMED]
        pkt = msp_packet(MSP_SET_RAW_RC, struct.pack('<8H', *rc))
        with self.sock_lock:
            if self.sock:
                try:
                    for _ in range(5):
                        self.sock.sendall(pkt)
                        time.sleep(0.03)
                    self.sock.close()
                except OSError:
                    pass
                self.sock = None


SWARM_FILE = os.path.join(os.path.expanduser('~'), '.ros', 'pluto_swarm.yaml')
SWARM_CHILD_ENV = 'PLUTO_SWARM_CHILD'


def _ros_arg(argv, name):
    val = None
    for a in argv:
        if a.startswith(name + ':='):
            val = a.split(':=', 1)[1]
    return val


def _swarm_drones(argv):
    if os.environ.get(SWARM_CHILD_ENV) or any(a.startswith('__ns:=') for a in argv):
        return None
    if str(_ros_arg(argv, 'swarm')).lower() in ('false', '0', 'no'):
        return None
    if (_ros_arg(argv, 'ip') or DRONE_IP) not in ('127.0.0.1', 'localhost'):
        return None
    try:
        with open(SWARM_FILE) as f:
            drones = (yaml.safe_load(f) or {}).get('drones') or []
    except (OSError, yaml.YAMLError):
        return None
    return drones if len(drones) > 1 else None


def run_swarm(drones, argv):
    import signal
    import subprocess
    import sys
    user_args = [a for a in argv[1:] if not a.startswith('port:=')]
    if '--ros-args' not in user_args:
        user_args.append('--ros-args')
    env = dict(os.environ, **{SWARM_CHILD_ENV: '1'})
    procs = []
    for d in drones:
        extra = ['-p', f'port:={int(d["msp_port"])}']
        if d.get('namespace'):
            extra += ['-r', f'__ns:=/{d["namespace"]}']
        print(f'[swarm] {d["name"]}: AprilTag {d["tag_id"]}, MSP port {d["msp_port"]}, '
              f'namespace /{d.get("namespace") or ""}', flush=True)
        procs.append(subprocess.Popen([sys.executable, os.path.realpath(__file__)] + user_args + extra,
                                      env=env))

    def stop(*_):
        for p in procs:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
    signal.signal(signal.SIGTERM, stop)
    try:
        for p in procs:
            p.wait()
    except KeyboardInterrupt:
        stop()
        for p in procs:
            try:
                p.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                p.kill()


def main(args=None):
    import sys
    drones = _swarm_drones(sys.argv if args is None else args)
    if drones:
        run_swarm(drones, sys.argv if args is None else args)
        return
    rclpy.init(args=args)
    node = PlutoNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
