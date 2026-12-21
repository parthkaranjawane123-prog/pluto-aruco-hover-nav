#!/usr/bin/env python3
import os
import signal
import subprocess
import sys
import threading
import time

import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
LQR_DIR = os.path.join(HERE, 'lqr_dob')
SWARM_FILE = os.path.expanduser('~/.ros/pluto_swarm.yaml')
RUN_DIR = '/tmp/pluto_swarm_run/lqr'
CONTROLLER_STOP_S = 20.0


def lower_display_priority(stop_after_s=120.0):
    done, t0 = set(), time.time()
    while time.time() - t0 < stop_after_s:
        for pid in os.listdir('/proc'):
            if not pid.isdigit() or pid in done:
                continue
            try:
                cmd = open(f'/proc/{pid}/cmdline', 'rb').read().replace(b'\0', b' ').decode(errors='ignore')
            except OSError:
                continue
            exe = os.path.basename(cmd.split(' ', 1)[0]) if cmd else ''
            if (exe == 'ign' and 'gazebo gui' in cmd) or exe == 'rviz2':
                try:
                    os.setpriority(os.PRIO_PROCESS, int(pid), 10)
                    print(f'[lqr_swarm] display process {pid} ({cmd.split()[0]}) at nice 10', flush=True)
                except OSError:
                    pass
                done.add(pid)
        time.sleep(2.0)


def main():
    trajectory = '--trajectory' in sys.argv
    threading.Thread(target=lower_display_priority, daemon=True).start()
    for _ in range(60):
        if os.path.isfile(SWARM_FILE):
            break
        time.sleep(0.5)
    drones = yaml.safe_load(open(SWARM_FILE))['drones']
    base = yaml.safe_load(open(os.path.join(LQR_DIR, 'config_swarm_sitl.yaml')))
    if trajectory:
        if os.environ.get('PLUTO_GCS_ARM') != '1':
            base['controller'].pop('arm_service', None)
        base['controller'].pop('land_setpoint_z', None)
    os.makedirs(RUN_DIR, exist_ok=True)
    env = dict(os.environ, PLUTO_SWARM_SCRIPTS=os.path.join(os.path.dirname(HERE), 'pluto_swarm', 'scripts'))

    def die_with_parent():
        import ctypes
        ctypes.CDLL('libc.so.6', use_errno=True).prctl(1, signal.SIGKILL)
    def start(args):
        return subprocess.Popen([sys.executable, *args], start_new_session=True, env=env, preexec_fn=die_with_parent)

    sim_t = ['--ros-args', '-p', 'use_sim_time:=true'] if os.environ.get('LQR_SIM_TIME', '1') != '0' else []

    bridge = start([os.path.join(LQR_DIR, 'swarm_bridge.py'), SWARM_FILE, *sim_t])
    links, ctrls, trajs = [], [], []
    for d in drones:
        name = str(d['name'])
        cfg = yaml.safe_load(yaml.safe_dump(base))
        cfg['drone']['name'] = name
        cfg['drone']['ip'] = '127.0.0.1'
        cfg['drone']['port'] = int(d['msp_port'])
        cfg['gains'] = os.path.join(LQR_DIR, 'autotune', os.path.basename(base['gains']))
        cfg['log_dir'] = RUN_DIR
        path = os.path.join(RUN_DIR, f'{name}.yaml')
        with open(path, 'w') as f:
            yaml.safe_dump(cfg, f, sort_keys=False)
        link_remap, ctrl_remap, traj_remap = [], [], []
        if not d.get('namespace'):
            names = ('control_state',) if trajectory else ('setpoint', 'arm', 'control_state')
            ctrl_remap = ['--ros-args'] + [a for t in names for a in ('-r', f'/{name}/drone/{t}:=/drone/{t}')]
            traj_remap = ['--ros-args', '-r', f'/{name}/drone/control_state:=/drone/control_state']
            link_remap = ['--ros-args', '-r', f'/{name}/drone/disarm:=/drone/disarm']
        print(f'[lqr_swarm] {name}: MSP 127.0.0.1:{d["msp_port"]}, swarm topics '
              f'{"/" + d["namespace"] if d.get("namespace") else ""}/drone/*, config {path}', flush=True)
        links.append(start([os.path.join(LQR_DIR, 'link.py'), path, *link_remap]))
        ctrls.append((name, path, ctrl_remap, traj_remap))
    time.sleep(2.0)
    if trajectory:
        trajs = [start([os.path.join(LQR_DIR, 'trajectory_swarm.py'), ctrls[0][1], SWARM_FILE, *sim_t])]
    ctrls = [start([os.path.join(LQR_DIR, 'controller.py'), path, *remap, *sim_t]) for _, path, remap, _ in ctrls]
    print(f'[lqr_swarm] {len(ctrls)} LQR-DOB controllers running (lqr_dob/controller.py)'
          + (' + trajectory_swarm.py (trajectory.py circle + wave, synchronized copy per drone)' if trajectory else ''), flush=True)

    stopping = []

    def stop(*_):
        stopping.append(1)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    while (not stopping and any(p.poll() is None for p in ctrls)
           and all(p.poll() is None for p in links + [bridge])
           and all(p.poll() in (None, 0) for p in trajs)):
        time.sleep(0.2)
    if any(p.poll() not in (None, 0) for p in trajs):
        print('[lqr_swarm] trajectory_swarm.py failed; landing every drone', flush=True)
    dead = [p.args[1] for p in links + [bridge] if p.poll() is not None]
    if dead and not stopping:
        print(f'[lqr_swarm] process ended: {dead}; stopping the rest', flush=True)
    elif not stopping:
        print('[lqr_swarm] every controller has landed and exited', flush=True)
    for p in trajs:
        if p.poll() is None:
            p.send_signal(signal.SIGINT)

    for p in ctrls:
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
    t_end = time.time() + CONTROLLER_STOP_S
    while time.time() < t_end and any(p.poll() is None for p in ctrls):
        time.sleep(0.2)
    for p in links + [bridge]:
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
    time.sleep(2.0)
    for p in ctrls + trajs + links + [bridge]:
        if p.poll() is None:
            p.kill()


if __name__ == '__main__':
    main()
