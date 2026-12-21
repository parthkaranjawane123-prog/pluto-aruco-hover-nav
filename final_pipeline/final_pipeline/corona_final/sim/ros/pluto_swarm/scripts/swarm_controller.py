#!/usr/bin/env python3
import csv
import os
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from drona.msg import ControlState
from geometry_msgs.msg import Point, PointStamped, PoseArray, PoseStamped
from nav_msgs.msg import Path as NavPath
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from std_srvs.srv import Trigger

import flow_plan
import oscillation_plan as osc
import waypoint_plan as wp

def config_dir():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('pluto_swarm'), 'config')


def load_drones(path):
    with open(path) as f:
        drones = (yaml.safe_load(f) or {}).get('drones') or []
    if not drones:
        raise RuntimeError(f'no drones in {path} - start the mission with line/circle.launch.py')
    return [(str(d['name']), f"/{d['namespace']}" if d.get('namespace') else '') for d in drones]


class SwarmController(Node):
    def __init__(self):
        super().__init__('swarm_controller')
        params = self.declare_parameter('params_file', '').value or os.path.join(config_dir(), 'swarm.yaml')
        self.mission_path = self.declare_parameter('mission_file', '').value or os.path.join(config_dir(), 'line.yaml')
        self.cfg = wp.load_config(params, self.mission_path)
        c = self.cfg
        cam_topic = self.declare_parameter('camera_info_topic', '').value
        if cam_topic:
            c['camera_info_topic'] = cam_topic
        c.setdefault('camera_info_topic', c['sim']['camera_info_topic'])
        self.osc_cfg = osc.load_settings(c)
        self.osc, self.osc_t0 = None, None
        self.planner = flow_plan if c['mission_type'] == 'formation' else wp
        self.requested = bool(self.declare_parameter('auto_start', False).value)
        self.drones = load_drones(c['swarm_file'])
        self.names = [n for n, _ in self.drones]
        self.n = len(self.names)
        self.states, self.vision, self.camera = {}, {}, None
        self.plan, self.leg, self.target = None, 0, None
        self.state, self.phase_t, self.good_since = 'WAITING', self.now(), None
        self.arm_futures, self.max_error, self.min_sep = [], 0.0, float('inf')

        self.status_pub = self.create_publisher(String, '/swarm/status', 1)
        self.sp_pubs, self.arm_clients, self.target_pubs, self.plan_pubs = [], [], [], []
        for i, (name, pre) in enumerate(self.drones):
            self.sp_pubs.append(self.create_publisher(Point, f'{pre}/drone/setpoint', 10))
            self.arm_clients.append(self.create_client(Trigger, f'{pre}/drone/arm'))
            self.target_pubs.append(self.create_publisher(PointStamped, f'/swarm/{name}/target', 10))
            self.plan_pubs.append(self.create_publisher(
                NavPath, f'/swarm/{name}/plan', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)))
            self.create_subscription(ControlState, f'{pre}/drone/control_state',
                                     lambda m, i=i: self.states.__setitem__(i, (m, time.monotonic())), 10)
            self.create_subscription(PoseArray, f'{pre}/apriltag/poses', lambda m, i=i: self.on_pose(i, m), 10)
        self.create_subscription(CameraInfo, c['camera_info_topic'], self.on_camera_info, 1)
        self.create_service(Trigger, '/swarm/start', self.srv_start)
        self.create_service(Trigger, '/swarm/hold', self.srv_hold)
        self.create_service(Trigger, '/swarm/land', self.srv_land)

        self.log_dir = Path(os.path.expanduser(c['log_directory']))
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.log_file = (self.log_dir / 'tracking.csv').open('w', newline='')
        self.writer = csv.writer(self.log_file)
        self.writer.writerow(['t', 'phase', 'drone', 'target_x', 'target_y', 'target_h',
                              'est_x', 'est_y', 'est_h', 'error_m'])
        self.create_timer(c['tick_s'], self.tick)
        if self.osc_cfg:
            self.create_timer(1.0 / self.osc_cfg['rate_hz'], self.osc_tick)
        self.get_logger().info(f'Ready: {self.n} drones {self.names}, {c["mission_type"]} mission '
                               f'{self.mission_path}. Start: ros2 service call /swarm/start std_srvs/srv/Trigger')
        self.get_logger().info('Oscillation after the formation' if self.osc_cfg else
                               'No oscillation (oscillation.enabled: false)')
        if self.requested:
            self.get_logger().info('auto_start: the mission starts as soon as every drone is ready')

    def now(self):
        return time.monotonic()

    def on_pose(self, i, msg):
        if msg.poses:
            p = msg.poses[0].position
            self.vision[i] = (np.array([p.x, p.y, p.z]), time.monotonic())

    def on_camera_info(self, msg):
        if self.camera is None and msg.width > 0:
            self.camera = wp.CameraModel(msg.k, msg.width, msg.height)
            self.get_logger().info(f'camera {msg.width}x{msg.height}, fx {msg.k[0]:.1f}')

    def fresh(self, need_vision=False):
        t, lim = time.monotonic(), self.cfg['fresh_s']
        for i in range(self.n):
            s = self.states.get(i)
            if s is None or t - s[1] > lim or s[0].pose_age_s > lim:
                return False
            if need_vision and (i not in self.vision or t - self.vision[i][1] > lim):
                return False
        return True

    def est(self, i):
        m = self.states[i][0]
        return np.array([m.est_x_m, m.est_y_m, m.est_h_m]), np.array([m.vel_x_mps, m.vel_y_mps, m.vel_h_mps])

    def srv_start(self, req, res):
        res.success = self.state == 'WAITING'
        res.message = ('Planning and starting as soon as every drone is fresh and disarmed' if res.success
                       else f'Mission already {self.state}; restart swarm_controller for a new one')
        self.requested = self.requested or res.success
        return res

    def srv_hold(self, req, res):
        self.freeze('hold requested')
        res.success, res.message = True, 'Holding every drone where it is'
        return res

    def srv_land(self, req, res):
        self.requested = False
        self.transition('LANDING')
        res.success, res.message = True, 'Landing all drones'
        return res

    def transition(self, state):
        self.state, self.phase_t, self.good_since = state, self.now(), None
        self.get_logger().info(f'Mission: {self.status()}')

    def status(self):
        if self.state in ('LEG', 'AT') and self.plan:
            return f'{self.state} {self.leg + 1}/{len(self.plan["legs"])} ({self.plan["legs"][self.leg]["kind"]})'
        return self.state

    def freeze(self, reason):
        if self.state in ('HOLD', 'LANDING', 'LANDED', 'WAITING'):
            return
        self.get_logger().error(f'{reason} -> HOLD (all drones hover where they are)')
        if self.target is not None:
            for i in range(self.n):
                if i in self.states:
                    e, _ = self.est(i)
                    if np.all(np.isfinite(e)) and e[2] >= self.cfg['height_limits'][0]:
                        self.target[i] = e
        self.transition('HOLD')

    def publish_targets(self):
        stamp = self.get_clock().now().to_msg()
        for i, p in enumerate(self.target):
            self.sp_pubs[i].publish(Point(x=float(p[0]), y=float(p[1]), z=float(p[2])))
            m = PointStamped()
            m.header.stamp = stamp
            m.point = Point(x=float(p[0] * 100), y=float(p[1] * 100), z=float(p[2] * 100))
            self.target_pubs[i].publish(m)

    def publish_plan(self, dt=0.1):
        rows = [[p] for p in self.plan['takeoff']]
        for leg in self.plan['legs']:
            for t in np.arange(0.0, leg['duration'] + dt, dt):
                for i, p in enumerate(wp.leg_positions(leg, min(t, leg['duration']))):
                    rows[i].append(p)
        if self.osc is not None:
            T = self.osc.s['duration_s'] or 1.0 / max(self.osc.s['frequency'], 1e-3)
            for t in np.arange(0.0, T + dt, dt):
                for i, p in enumerate(self.osc.setpoints(t)):
                    rows[i].append(p)
        stamp = self.get_clock().now().to_msg()
        for i, pts in enumerate(rows):
            msg = NavPath()
            msg.header.frame_id, msg.header.stamp = 'swarm', stamp
            for p in pts:
                ps = PoseStamped()
                ps.header = msg.header
                ps.pose.position = Point(x=float(p[0]), y=float(-p[1]), z=float(p[2]))
                ps.pose.orientation.w = 1.0
                msg.poses.append(ps)
            self.plan_pubs[i].publish(msg)
        self.get_logger().info(f'Planned trajectories on /swarm/<name>/plan ({len(rows[0])} points per drone)')

    def publish_land(self):
        for pub in self.sp_pubs:
            pub.publish(Point(x=0.0, y=0.0, z=0.0))

    def all_arrived(self, goals):
        c = self.cfg
        for i in range(self.n):
            e, v = self.est(i)
            if self.states[i][0].state != ControlState.FLYING:
                return False
            if not (np.all(np.isfinite(e)) and np.all(np.isfinite(v))):
                return False
            if np.linalg.norm(e - goals[i]) > c['arrive_tolerance'] or np.linalg.norm(v) > c['settle_speed']:
                return False
        return True

    def check_flight(self):
        if not self.fresh():
            stale = [self.names[i] for i in range(self.n) if i not in self.states
                     or time.monotonic() - self.states[i][1] > self.cfg['fresh_s']
                     or self.states[i][0].pose_age_s > self.cfg['fresh_s']]
            self.freeze(f'camera pose / controller state stale for {stale}')
            return False
        if any(self.states[i][0].state in (ControlState.DISARMED, ControlState.LANDING) for i in range(self.n)):
            self.freeze('a drone controller stopped flying')
            return False
        pos = [self.est(i)[0] for i in range(self.n)]
        if self.n > 1 and all(np.all(np.isfinite(p)) for p in pos):
            sep = min(np.linalg.norm(pos[i] - pos[j]) for i in range(self.n) for j in range(i + 1, self.n))
            if self.state != 'TAKEOFF':
                self.min_sep = min(self.min_sep, sep)
            if sep < self.cfg['separation_freeze_factor'] * self.cfg['min_separation']:
                self.freeze(f'two drones only {sep:.3f} m apart')
                return False
        return True

    def record(self):
        if self.target is None:
            return
        t = self.now()
        for i, name in enumerate(self.names):
            if i not in self.states:
                continue
            e, _ = self.est(i)
            err = float(np.linalg.norm(e - self.target[i])) if np.all(np.isfinite(e)) else float('nan')
            self.writer.writerow([f'{t:.2f}', self.status(), name, *np.round(self.target[i], 4),
                                  *np.round(e, 4), round(err, 4)])

    def make_plan(self):
        ground = [self.vision[i][0] for i in range(self.n)]
        self.get_logger().info(f'Planning ({self.cfg["mission_type"]}) ...')
        t0 = time.monotonic()
        plan = self.planner.make_plan(self.cfg, self.names, ground, self.camera)
        self.get_logger().info(f'Plan ({time.monotonic() - t0:.1f} s):\n' + wp.describe(plan)
                               + (f'\n  slot assignment: {plan["assignment"]}' if 'assignment' in plan else ''))
        self.get_logger().info(f'Plan saved: {wp.write_plan(plan, self.log_dir, self.cfg["tick_s"])}')
        return plan

    def make_oscillation(self):
        if not self.osc_cfg:
            return None
        final = self.plan['legs'][-1]['goals'] if self.plan['legs'] else self.plan['takeoff']
        circle = self.cfg['mission_type'] == 'formation' and self.cfg['formation'].get('type') == 'circle'
        if self.osc_cfg['orbit'] and not circle:
            self.get_logger().info('orbit: true ignored (only for circle formations)')
        o = osc.Oscillation(self.osc_cfg, final, orbit=self.osc_cfg['orbit'] and circle,
                            max_speed_xy=0.9 * float(self.cfg['controller']['setpoint_speed_xy']))
        speed = o.check(self.cfg, [self.vision[i][0][2] for i in range(self.n)], self.camera, self.names,
                        wp.check_visible)
        self.get_logger().info(o.describe(self.names) + f'\n  peak commanded vertical speed {speed:.3f} m/s')
        return o

    def finish(self):
        self.get_logger().info(
            f'Mission done. Max following error {self.max_error:.3f} m, '
            f'closest approach {self.min_sep:.3f} m. Log: {self.log_dir / "tracking.csv"}')
        self.transition('LANDING' if self.cfg['land_at_end'] else 'COMPLETE')

    def tick(self):
        c = self.cfg
        self.status_pub.publish(String(data=self.status()))
        now = self.now()
        if self.state == 'WAITING':
            if not self.requested or self.camera is None or not self.fresh(need_vision=True):
                return
            if not all(cl.service_is_ready() for cl in self.arm_clients):
                return
            if any(self.states[i][0].state != ControlState.DISARMED for i in range(self.n)):
                self.get_logger().error('every drone must be DISARMED on the ground to start',
                                        throttle_duration_sec=c['arm_timeout_s'])
                return
            try:
                self.plan = self.make_plan()
                self.osc = self.make_oscillation()
                self.publish_plan()
            except (ValueError, RuntimeError) as exc:
                self.get_logger().error(f'Plan refused: {exc}')
                self.requested = False
                return
            self.target = self.plan['takeoff'].copy()
            self.arm_futures = [cl.call_async(Trigger.Request()) for cl in self.arm_clients]
            self.transition('ARMING')

        elif self.state == 'ARMING':
            if all(f.done() for f in self.arm_futures):
                bad = [self.names[i] for i, f in enumerate(self.arm_futures)
                       if f.exception() is not None or not f.result().success]
                if bad:
                    self.get_logger().error(f'arming refused by {bad}; disarming everyone')
                    self.transition('LANDING')
                    return
                self.transition('TAKEOFF')
                self.publish_targets()
            elif now - self.phase_t > c['arm_timeout_s']:
                self.get_logger().error('arming timed out')
                self.transition('LANDING')

        elif self.state in ('TAKEOFF', 'LEG', 'AT', 'OSC_WAIT', 'OSCILLATING', 'COMPLETE'):
            if not self.check_flight():
                pass
            elif self.state == 'TAKEOFF':
                if self.all_arrived(self.plan['takeoff']):
                    self.good_since = self.good_since or now
                    if now - self.good_since >= c['takeoff_settle_s']:
                        self.leg = 0
                        self.start_leg()
                else:
                    self.good_since = None
                    if now - self.phase_t > c['takeoff_timeout_s']:
                        self.freeze(f'take-off did not settle within {c["takeoff_timeout_s"]} s')
            elif self.state == 'LEG':
                leg = self.plan['legs'][self.leg]
                elapsed = now - self.phase_t
                self.target = wp.leg_positions(leg, elapsed)
                errs = [np.linalg.norm(self.est(i)[0] - self.target[i]) for i in range(self.n)]
                worst = max(errs)
                if np.isfinite(worst):
                    self.max_error = max(self.max_error, worst)
                if worst > c['max_tracking_error']:
                    self.freeze(f'{self.names[int(np.argmax(errs))]} is {worst:.3f} m off its trajectory')
                elif elapsed >= leg['duration']:
                    self.transition('AT')
            elif self.state == 'AT':
                goals = self.plan['legs'][self.leg]['goals']
                last = self.leg + 1 >= len(self.plan['legs'])
                if self.all_arrived(goals):
                    self.good_since = self.good_since or now
                    if now - self.good_since >= (0.0 if last and self.osc else c['hold_time']):
                        if not last:
                            self.leg += 1
                            self.start_leg()
                        elif self.osc:
                            self.target = self.osc.means.copy()
                            self.transition('OSC_WAIT')
                        else:
                            self.finish()
                            if self.state == 'LANDING':
                                return
                else:
                    self.good_since = None
                    if now - self.phase_t > c['waypoint_timeout_s']:
                        self.freeze(f'leg {self.leg + 1} end not reached by every drone within '
                                    f'{c["waypoint_timeout_s"]} s')
            elif self.state == 'OSC_WAIT':
                if self.all_arrived(self.osc.means):
                    self.good_since = self.good_since or now
                    if now - self.good_since >= self.osc.s['start_delay_s']:
                        self.start_oscillation()
                else:
                    self.good_since = None
                    if now - self.phase_t > c['waypoint_timeout_s']:
                        self.freeze(f'mean positions not held by every drone within {c["waypoint_timeout_s"]} s')
            elif self.state == 'OSCILLATING':
                errs = [np.linalg.norm(self.est(i)[0] - self.target[i]) for i in range(self.n)]
                worst = max(errs)
                if np.isfinite(worst):
                    self.max_error = max(self.max_error, worst)
                if worst > self.osc.s['max_tracking_error']:
                    self.freeze(f'{self.names[int(np.argmax(errs))]} is {worst:.3f} m off its oscillation setpoint')
            if self.state in ('TAKEOFF', 'LEG', 'AT', 'OSC_WAIT', 'COMPLETE'):
                self.publish_targets()

        elif self.state == 'HOLD':
            if self.target is not None:
                self.publish_targets()

        elif self.state == 'LANDING':
            self.publish_land()
            if len(self.states) == self.n and all(s[0].state == ControlState.DISARMED for s in self.states.values()):
                self.transition('LANDED')
        self.record()

    def start_leg(self):
        self.transition('LEG')
        self.target = wp.leg_positions(self.plan['legs'][self.leg], 0.0)

    def start_oscillation(self):
        self.osc.reset()
        self.transition('OSCILLATING')
        self.osc_t0 = self.now()
        self.osc_tick()

    def osc_tick(self):
        if self.state != 'OSCILLATING':
            return
        t = self.now() - self.osc_t0
        T = self.osc.s['duration_s']
        if T > 0 and t >= T:
            self.target = self.osc.final_setpoints()
            self.publish_targets()
            self.get_logger().info(f'Oscillation done after {T:.1f} s')
            self.finish()
            return
        self.target = self.osc.setpoints(t)
        self.publish_targets()


def main(args=None):
    rclpy.init(args=args)
    node = SwarmController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.log_file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
