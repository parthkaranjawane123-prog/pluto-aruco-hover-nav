#!/usr/bin/env python3
import math
import socket
import struct
import threading
import time

import os
import sys

import rclpy
import yaml
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu, MagneticField, Range
from std_msgs.msg import Float32MultiArray, Int16, Int16MultiArray
from std_srvs.srv import Trigger

MSP_RAW_IMU, MSP_MOTOR, MSP_ATTITUDE, MSP_ALTITUDE, MSP_ANALOG = 102, 104, 108, 109, 110
MSP_SET_RAW_RC, MSP_SET_COMMAND, MSP_TOF_RANGE = 200, 217, 125
CMD_LAND = 2
SEND_PERIOD_S = 0.022
TELEMETRY_DIVIDER, ANALOG_DIVIDER = 2, 20
ACC_LSB_PER_G, GYRO_LSB_PER_DPS, G = 512.0, 16.4, 9.80665
TOF_FOV_RAD, TOF_MIN_M, TOF_MAX_M = math.radians(25.0), 0.03, 2.0
TOF_FLAG_OK, TOF_FLAG_IN_RANGE, TOF_FLAG_MEASURED = 0x01, 0x02, 0x04
DISARM_RC = [1500, 1500, 1000, 1500, 1500, 1500, 1500, 1000]
LAND_THROTTLE, LAND_TIME_S = 1420, 6.0


def msp_packet(cmd, payload=b''):
    body = bytes([len(payload), cmd]) + payload
    crc = 0
    for b in body:
        crc ^= b
    return b'$M<' + body + bytes([crc])


def quat_from_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2), math.cos(y / 2), math.sin(y / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def decode_tof(p):
    raw_mm, filt_mm, status, flags = struct.unpack('<HHBB', bytes(p[:6]))
    need = TOF_FLAG_OK | TOF_FLAG_IN_RANGE | TOF_FLAG_MEASURED
    if (flags & need) != need or status != 0:
        return math.inf
    return -math.inf if raw_mm / 1000.0 < TOF_MIN_M else raw_mm / 1000.0


class Link(Node):
    def __init__(self, name, ip, port=23, cmd_timeout_s=0.5, proxy_port=0):
        super().__init__('link', namespace=f'/{name}')
        self.ip, self.port, self.cmd_timeout = ip, int(port), float(cmd_timeout_s)
        self.client = None
        self.send_lock = threading.Lock()
        self.rc = list(DISARM_RC)
        self.t_cmd = None
        self.mode, self.mode_t = 'FORWARD', time.monotonic()
        self.pending = None
        self.att = None
        self.lock = threading.Lock()
        self.sock = None
        self.tick = 0
        self.pub_imu = self.create_publisher(Imu, 'drone/imu', 10)
        self.pub_att = self.create_publisher(Vector3, 'drone/attitude', 10)
        self.pub_mag = self.create_publisher(MagneticField, 'drone/magnetometer', 10)
        self.pub_baro = self.create_publisher(Float32MultiArray, 'drone/barometer', 10)
        self.pub_bat = self.create_publisher(BatteryState, 'drone/battery', 10)
        self.pub_rc = self.create_publisher(Int16MultiArray, 'drone/rc', 10)
        self.pub_motor = self.create_publisher(Int16MultiArray, 'drone/motors', 10)
        self.pub_tof = self.create_publisher(Range, 'drone/tof', 10)
        self.create_subscription(Int16MultiArray, 'drone/rc_command', self.on_rc, 10)
        self.create_subscription(Int16, 'drone/msp_command', self.on_cmd, 10)
        self.create_service(Trigger, 'drone/disarm', self.srv_disarm)
        self.t_rx = 0.0
        self.connect()
        threading.Thread(target=self.conn_loop, daemon=True).start()
        self.create_timer(SEND_PERIOD_S, self.send_tick)
        if int(proxy_port):
            threading.Thread(target=self.proxy_server, args=(int(proxy_port),), daemon=True).start()

    def connect(self):
        try:
            s = socket.create_connection((self.ip, self.port), timeout=2.0)
        except OSError as e:
            self.get_logger().warn(f'link: cannot connect to {self.ip}:{self.port} ({e}); retrying', throttle_duration_sec=10.0)
            return False
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.settimeout(0.2)
        with self.lock:
            if self.mode != 'DISARMED':
                self.mode, self.rc, self.t_cmd = 'FORWARD', list(DISARM_RC), None
        self.t_rx = time.monotonic()
        self.sock = s
        threading.Thread(target=self.rx_loop, args=(s,), daemon=True).start()
        self.get_logger().info(f'link: connected to {self.ip}:{self.port}')
        return True

    def conn_loop(self):
        while rclpy.ok():
            time.sleep(0.5)
            s = self.sock
            if s is None:
                self.connect()
            elif time.monotonic() - self.t_rx > 3.0:
                self.get_logger().error('link: no data from the drone for 3 s: reconnecting')
                self.sock = None
                try:
                    s.close()
                except OSError:
                    pass

    def proxy_server(self, port):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(('127.0.0.1', port))
        srv.listen(1)
        self.get_logger().info(f'link: proxy on 127.0.0.1:{port} (an MSP program can fly through this link)')
        while rclpy.ok():
            c, addr = srv.accept()
            c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self.lock:
                if self.client is not None:
                    c.close()
                    continue
                self.client = c
            self.get_logger().info(f'link: proxy client connected {addr}: forwarding its MSP, our own sending paused')
            self.proxy_client(c)
            with self.lock:
                self.client = None
            self.get_logger().warn('link: proxy client disconnected: back to rc_command (failsafe lands if armed)')

    def proxy_client(self, c):
        buf = bytearray()
        while rclpy.ok():
            try:
                chunk = c.recv(4096)
            except OSError:
                break
            if not chunk:
                break
            buf += chunk
            while True:
                i = buf.find(b'$M<')
                if i < 0:
                    del buf[:max(0, len(buf) - 2)]
                    break
                del buf[:i]
                if len(buf) < 6 or len(buf) < 6 + buf[3]:
                    break
                frame = bytes(buf[:6 + buf[3]])
                del buf[:6 + buf[3]]
                cmd = frame[4]
                with self.lock:
                    flying = self.mode == 'FORWARD'
                    if cmd == MSP_SET_RAW_RC and len(frame) >= 6 + 16:
                        rc = list(struct.unpack('<8H', frame[5:21]))
                        if flying:
                            self.rc, self.t_cmd = rc, time.monotonic()
                if cmd in (MSP_SET_RAW_RC, MSP_SET_COMMAND) and not flying:
                    continue
                if cmd == MSP_SET_RAW_RC and len(frame) >= 6 + 16:
                    self.pub_rc.publish(Int16MultiArray(data=[int(v) for v in rc]))
                try:
                    with self.send_lock:
                        if self.sock is not None:
                            self.sock.sendall(frame)
                except OSError as e:
                    self.get_logger().error(f'link: proxy send failed: {e}', throttle_duration_sec=2.0)
        try:
            c.close()
        except OSError:
            pass

    def on_rc(self, m):
        if len(m.data) != 8:
            return
        with self.lock:
            if self.client is not None:
                return
            if self.mode == 'FORWARD':
                self.rc = [int(v) for v in m.data]
            self.t_cmd = time.monotonic()

    def on_cmd(self, m):
        with self.lock:
            self.pending = int(m.data)
        self.get_logger().info(f'link: MSP command {m.data} ({"land" if m.data == CMD_LAND else "take-off" if m.data == 1 else "?"})')

    def srv_disarm(self, req, res):
        with self.lock:
            self.mode, self.rc = 'DISARMED', list(DISARM_RC)
        self.get_logger().warn('link: DISARM (service); rc_command ignored from now on')
        res.success, res.message = True, 'disarmed'
        return res

    def send_tick(self):
        now = time.monotonic()
        self.tick += 1
        with self.lock:
            armed = self.rc[7] >= 1300
            proxied = self.client is not None
            if self.mode == 'FORWARD' and armed and (self.t_cmd is None or now - self.t_cmd > self.cmd_timeout):
                self.mode, self.mode_t, self.pending = 'LANDING', now, CMD_LAND
                self.get_logger().error(f'link: no rc_command for {self.cmd_timeout} s while armed: LAND, then disarm')
            if self.mode == 'LANDING':
                self.rc = [1500, 1500, LAND_THROTTLE, 1500, 1500, 1500, 1500, 1500]
                if now - self.mode_t > LAND_TIME_S:
                    self.mode, self.rc, self.t_cmd = 'FORWARD', list(DISARM_RC), None
                    self.get_logger().info('link: landing time over: DISARMED (waiting for a new rc_command)')
            if proxied and self.mode == 'FORWARD':
                return
            rc = [int(max(900, min(2100, v))) for v in self.rc]
            data = msp_packet(MSP_SET_RAW_RC, struct.pack('<8H', *rc))
            if self.pending is not None:
                data += msp_packet(MSP_SET_COMMAND, struct.pack('<H', self.pending))
                self.pending = None
        if self.tick % TELEMETRY_DIVIDER == 0 and not proxied:
            for c in (MSP_ATTITUDE, MSP_RAW_IMU, MSP_ALTITUDE, MSP_MOTOR, MSP_TOF_RANGE):
                data += msp_packet(c)
        if self.tick % ANALOG_DIVIDER == 0 and not proxied:
            data += msp_packet(MSP_ANALOG)
        try:
            with self.send_lock:
                if self.sock is None:
                    return
                self.sock.sendall(data)
        except OSError as e:
            self.get_logger().error(f'link: send failed: {e}', throttle_duration_sec=2.0)
        self.pub_rc.publish(Int16MultiArray(data=rc))

    def rx_loop(self, sock):
        buf = bytearray()
        while rclpy.ok() and self.sock is sock:
            try:
                chunk = sock.recv(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            if not chunk:
                self.get_logger().error('link: drone closed the connection')
                self.t_rx = 0.0
                break
            self.t_rx = time.monotonic()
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
                p = bytes(buf[5:5 + size])
                raw = bytes(buf[:6 + size])
                del buf[:6 + size]
                c = self.client
                if c is not None:
                    try:
                        c.sendall(raw)
                    except OSError:
                        pass
                if ok:
                    try:
                        self.parse(cmd, p)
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
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = [a / ACC_LSB_PER_G * G for a in v[0:3]]
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = [math.radians(g / GYRO_LSB_PER_DPS) for g in v[3:6]]
            if self.att:
                m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z = quat_from_rpy(*[math.radians(a) for a in self.att])
            else:
                m.orientation_covariance[0] = -1.0
            self.pub_imu.publish(m)
            mag = MagneticField()
            mag.header.stamp, mag.header.frame_id = stamp, 'pluto'
            mag.magnetic_field.x, mag.magnetic_field.y, mag.magnetic_field.z = [float(a) for a in v[6:9]]
            self.pub_mag.publish(mag)
        elif cmd == MSP_ALTITUDE and len(p) >= 6:
            alt_cm, vario = struct.unpack('<ih', p[:6])
            self.pub_baro.publish(Float32MultiArray(data=[alt_cm / 100.0, vario / 100.0]))
        elif cmd == MSP_TOF_RANGE and len(p) >= 6:
            r = Range()
            r.header.stamp, r.header.frame_id = stamp, 'pluto_tof'
            r.radiation_type, r.field_of_view, r.min_range, r.max_range = Range.INFRARED, TOF_FOV_RAD, TOF_MIN_M, TOF_MAX_M
            r.range = decode_tof(p)
            self.pub_tof.publish(r)
        elif cmd == MSP_MOTOR and len(p) >= 8:
            self.pub_motor.publish(Int16MultiArray(data=list(struct.unpack('<4H', p[:8]))))
        elif cmd == MSP_ANALOG and len(p) >= 10:
            vbat_mv, ma, mah_used, mah_left, soc, warn = struct.unpack('<HHHHBB', p[:10])
            b = BatteryState()
            b.header.stamp = stamp
            b.voltage, b.current, b.charge, b.percentage, b.present = vbat_mv / 1000.0, -ma / 1000.0, mah_left / 1000.0, soc / 100.0, True
            self.pub_bat.publish(b)

    def shutdown(self):
        try:
            pkt = msp_packet(MSP_SET_RAW_RC, struct.pack('<8H', *DISARM_RC))
            for _ in range(5):
                with self.send_lock:
                    if self.sock is not None:
                        self.sock.sendall(pkt)
                time.sleep(0.03)
            if self.sock is not None:
                self.sock.close()
        except OSError:
            pass
        print('link: disarm packets sent, connection closed', flush=True)


def main():
    cfg = yaml.safe_load(open(sys.argv[1] if len(sys.argv) > 1 else
                              os.path.join(os.path.dirname(os.path.abspath(__file__)), 'config.yaml')))
    d = cfg['drone']
    rclpy.init()
    L = cfg.get('link', {}) or {}
    node = Link(d['name'], d['ip'], d.get('port', 23), L.get('cmd_timeout_s', 0.5), L.get('proxy_port', 0))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
