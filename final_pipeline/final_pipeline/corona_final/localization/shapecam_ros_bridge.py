#!/usr/bin/env python3
import argparse, json, math, os, socket, time
from pathlib import Path
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseArray
from std_msgs.msg import Float64

UNITS = 10.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True, help='tag:name[,tag:name], e.g. 6:drone3')
    ap.add_argument('--port', type=int, default=8766)
    ap.add_argument('--log')
    ap.add_argument('--yaw-const', type=float, default=None, help='publish this heading (deg) instead of the camera yaw: no yaw control')
    a = ap.parse_args()
    names = {int(k): v for k, v in (x.split(':') for x in a.map.split(','))}
    rclpy.init()
    node = Node('shapecam_bridge')
    pp = {t: node.create_publisher(PoseArray, f'/{n}/whycon/poses', 10) for t, n in names.items()}
    pr = {t: node.create_publisher(PoseArray, f'/{n}/whycon/raw', 10) for t, n in names.items()}
    py = {t: node.create_publisher(Float64, f'/{n}/tag/yaw', 10) for t, n in names.items()}
    pyr = {t: node.create_publisher(Float64, f'/{n}/tag/yaw_raw', 10) for t, n in names.items()}
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', a.port)); s.settimeout(1.0)
    log = open(a.log, 'a', buffering=1) if a.log else None
    n_pkt = n_pub = 0; t_print = time.time(); last = {}
    print(f'bridge: UDP {a.port} -> {names}', flush=True)
    while rclpy.ok():
        try:
            b, _ = s.recvfrom(65536)
        except socket.timeout:
            b = None
        now = time.time()
        if b:
            pkt = json.loads(b); n_pkt += 1
            latest = Path(os.environ.get('PLUTO_LOGS') or Path(__file__).resolve().parents[1] / 'logs' / 'runtime') / 'camera' / 'latest_poses.json'
            latest.parent.mkdir(parents=True, exist_ok=True)
            tmp = latest.with_suffix('.tmp')
            tmp.write_text(json.dumps(dict(pkt, received=time.time())))
            tmp.replace(latest)
            proc = pkt.get('m_sent', 0) - pkt.get('m_capture', 0)
            t_cap = now - (proc if 0 < proc < 0.3 else 0.0)
            if log:
                pkt['t_recv'] = now; pkt['t_cap_pc'] = t_cap; log.write(json.dumps(pkt) + '\n')
            cam_h = pkt.get('cam_pos', [0, 0, 2.72])[2]
            for m in pkt.get('markers', []):
                t = m.get('tag')
                if t not in names or m.get('tag_conf', 0) < 0.8:
                    continue
                x, y, z = m['xyz']
                msg = PoseArray()
                msg.header.frame_id = 'swarm'
                msg.header.stamp.sec = int(t_cap); msg.header.stamp.nanosec = int((t_cap % 1) * 1e9)
                p = Pose(); p.position.x = x * UNITS; p.position.y = -y * UNITS; p.position.z = (cam_h - z) * UNITS
                p.orientation.w = 1.0
                msg.poses.append(p)
                pp[t].publish(msg); pr[t].publish(msg)
                if a.yaw_const is not None:
                    py[t].publish(Float64(data=a.yaw_const)); pyr[t].publish(Float64(data=a.yaw_const))
                elif 'yaw' in m and m.get('yaw_conf', 0) >= 0.5:
                    yd = -math.degrees(m['yaw']); yd = (yd + 180.0) % 360.0 - 180.0
                    py[t].publish(Float64(data=yd)); pyr[t].publish(Float64(data=yd))
                n_pub += 1; last[t] = (x, y, z, m.get('yaw'))
        if now - t_print >= 1.0:
            print(f'{now:.1f} {n_pkt} pkt/s, published {n_pub}  ' +
                  '  '.join(f'#{t}>{names[t]} {v[0]:+.3f},{v[1]:+.3f},{v[2]:.3f} yaw {math.degrees(v[3]) if v[3] is not None else float("nan"):+.0f}' for t, v in last.items()), flush=True)
            n_pkt = n_pub = 0; t_print = now; last = {}
    rclpy.shutdown()


if __name__ == '__main__':
    main()
