#!/usr/bin/env python3
import json
import os
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Pose, PoseArray

from drona.msg import ControlState

WS = os.environ.get('PLUTO_WS') or os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', '..'))
RUNNER = os.path.join(WS, 'monitoring', 'gcs', 'backend', 'tools', 'elq_swarm_gcs.py')
sys.path.insert(0, os.path.join(WS, 'monitoring', 'gcs', 'backend'))
from app.services.gazebo_cfg import runner_args
CS = {'OFF': ControlState.DISARMED, 'IDLE': ControlState.ARMED, 'RAMP': ControlState.TAKEOFF,
      'CLIMB': ControlState.TAKEOFF, 'HOLD': ControlState.FLYING, 'MISSION': ControlState.FLYING,
      'STREAM': ControlState.FLYING, 'LAND': ControlState.LANDING, 'LANDED': ControlState.DISARMED,
      'KILLED': ControlState.DISARMED}


class GcsLinkElq(Node):
    def __init__(self):
        super().__init__('gcs_link_elq')
        n = int(self.declare_parameter('drones', 4).value)
        self.log_dir = os.path.expanduser(self.declare_parameter('log_dir', os.path.join(os.environ.get('PLUTO_LOGS') or os.path.join(os.environ.get('PLUTO_WS') or os.environ.get('PLUTO_ROOT') or os.getcwd(), 'logs', 'runtime'), 'gazebo')).value)
        camera_model = self.declare_parameter('camera_model', 'synthetic').value
        self.names = [f'drone{i}' for i in range(1, n + 1)]
        self.prefix = {nm: ('' if i == 0 else f'/pluto_{i + 1}') for i, nm in enumerate(self.names)}
        self.pose_pub = {nm: self.create_publisher(PoseArray, f'{self.prefix[nm]}/apriltag/poses', 10)
                         for nm in self.names} if camera_model == 'synthetic' else {}
        self.status, self.runner, self.runner_log = {}, None, None
        self.landing = False
        self.ack_pub = self.create_publisher(String, '/gcs/command_ack', 10)
        self.ctl_pub = self.create_publisher(String, '/swarm/gcs/ctl', 10)
        self.cmd_pub = {nm: self.create_publisher(String, f'/{nm}/elq/cmd', 10) for nm in self.names}
        self.cs_pub = {nm: self.create_publisher(ControlState, f'{self.prefix[nm]}/drone/control_state', 10)
                       for nm in self.names}
        for nm in self.names:
            self.create_subscription(String, f'/{nm}/elq/status', lambda m, nm=nm: self.on_status(nm, m), 10)
        self.create_subscription(String, '/gcs/command', self.on_command, 10)
        self.status_pub = None
        self.create_timer(1.0, self.tick_status)
        self.get_logger().info(f'{self.names}: waiting for /gcs/command from the Pluto GCS ( runner {RUNNER} )')

    def on_status(self, nm, m):
        try:
            s = json.loads(m.data)
        except ValueError:
            return
        self.status[nm] = (time.time(), s)
        est, ref, vel = (s.get(k) or [0.0, 0.0, 0.0] for k in ('est', 'ref', 'vel'))
        c = ControlState()
        c.header.stamp = self.get_clock().now().to_msg()
        c.est_x_m, c.est_y_m, c.est_h_m = (float(v) for v in est[:3])
        c.tgt_x_m, c.tgt_y_m, c.tgt_h_m = (float(v) for v in ref[:3])
        c.err_x_cm, c.err_y_cm, c.err_h_cm = (100.0 * float(ref[k] - est[k]) for k in range(3))
        c.vel_x_mps, c.vel_y_mps, c.vel_h_mps = (float(v) for v in vel[:3])
        c.pose_age_s = float(min(99.0, s.get('pose_age') or 0.0))
        c.state = CS.get(s.get('state'), ControlState.DISARMED)
        self.cs_pub[nm].publish(c)
        if nm in self.pose_pub and s.get('pose_age', 99.0) < 0.3:
            pose = Pose()
            pose.position.x, pose.position.y = c.est_x_m, c.est_y_m
            pose.position.z = 4.0 - c.est_h_m
            pose.orientation.w = 1.0
            poses = PoseArray()
            poses.header = c.header
            poses.poses = [pose]
            self.pose_pub[nm].publish(poses)

    def tick_status(self):
        now = time.time()
        fresh = [nm for nm in self.names if nm in self.status and now - self.status[nm][0] < 2.0]
        if self.status_pub is None and len(fresh) == len(self.names):
            self.status_pub = self.create_publisher(String, '/swarm/status', 10)
            self.get_logger().info('every drone link is up: /swarm/status published, ready for the GCS Start')
        if self.status_pub is not None:
            parts = [f"{nm} {self.status[nm][1].get('state', '?')} h {self.status[nm][1].get('est', [0, 0, 0])[2]:.2f}"
                     for nm in fresh]
            run = 'mission running' if self.runner_alive() else 'idle'
            self.status_pub.publish(String(data=f'{run} | ' + ', '.join(parts)))

    def ack(self, cid, ok, detail):
        self.ack_pub.publish(String(data=json.dumps({'id': cid, 'ok': ok, 'detail': detail})))
        (self.get_logger().info if ok else self.get_logger().warn)(f'{cid}: {"OK" if ok else "REFUSED"} {detail}')

    def runner_alive(self):
        return self.runner is not None and self.runner.poll() is None

    def targets(self, scope):
        if scope in (None, '', 'all'):
            return list(self.names)
        out = []
        for x in str(scope).split(','):
            x = x.strip()
            if x.isdigit() and 1 <= int(x) <= len(self.names):
                out.append(self.names[int(x) - 1])
        return out

    def on_command(self, msg):
        try:
            c = json.loads(msg.data)
        except ValueError:
            return
        cid, action, scope = c.get('id', ''), c.get('action'), c.get('scope', 'all')
        names = self.targets(scope)
        if not names:
            return self.ack(cid, False, f'no drone {scope}')
        if action == 'start':
            return self.start(cid, c.get('mission') or {})
        if action in ('hover', 'resume'):
            if not self.runner_alive():
                return self.ack(cid, False, 'no mission is running')
            self.ctl_pub.publish(String(data='hold' if action == 'hover' else 'resume'))
            return self.ack(cid, True, 'every drone holds in place' if action == 'hover' else 'mission resumes')
        if action == 'land':
            if scope in (None, '', 'all') and self.runner_alive():
                self.request_land()
            else:
                for nm in names:
                    for _ in range(3):
                        self.cmd_pub[nm].publish(String(data='land'))
            return self.ack(cid, True, f'landing {", ".join(names)}')
        if action == 'cutoff':
            for nm in names:
                for _ in range(3):
                    self.cmd_pub[nm].publish(String(data='kill'))
            return self.ack(cid, True, f'motors off {", ".join(names)}')
        self.ack(cid, False, f'unknown action {action!r}')

    def start(self, cid, m):
        if self.runner_alive():
            return self.ack(cid, False, 'a mission is already running')
        want = int(m.get('drones') or len(self.names))
        if want != len(self.names):
            return self.ack(cid, False, f'{want} drones asked, Gazebo has {len(self.names)}')
        busy = [nm for nm in self.names if self.status.get(nm, (0, {}))[1].get('state') not in ('OFF', 'LANDED', None)]
        if busy:
            return self.ack(cid, False, f'already flying: {busy}')
        kind = str(m.get('kind', 'circle'))
        if kind not in ('line', 'circle'):
            return self.ack(cid, False, f'unknown formation {kind!r}')
        a = runner_args(m)
        os.makedirs(self.log_dir, exist_ok=True)
        self.runner_log = os.path.join(self.log_dir, time.strftime('fly_gazebo_%Y%m%d_%H%M%S.txt'))
        env = dict(os.environ, ELQ_HOST=os.path.join(WS, 'swarm'), PYTHONNOUSERSITE='1', PYTHONUNBUFFERED='1')
        argv = [sys.executable, '-u', RUNNER, ','.join(self.names)] + a
        with open(self.runner_log, 'w') as f:
            f.write('# ' + ' '.join(argv) + '\n')
        self.landing = False
        self.runner = subprocess.Popen(argv, stdout=open(self.runner_log, 'a'), stderr=subprocess.STDOUT, env=env,
                                       start_new_session=True)
        self.ack(cid, True, f'accepted: {kind}, {len(self.names)} drones, failsafe '
                            f'{"ON" if m.get("sep_guard") else "OFF"} ( runner log {self.runner_log} )')

    def request_land(self):
        if self.runner_alive() and not self.landing:
            self.runner.send_signal(signal.SIGINT)
            self.landing = True

    def stop(self):
        if self.runner_alive():
            self.request_land()
            try:
                self.runner.wait(40)
            except subprocess.TimeoutExpired:
                self.runner.kill()


def main():
    rclpy.init()
    node = GcsLinkElq()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
