#!/usr/bin/env python3
import importlib.util
import os
from pathlib import Path
import sys


def main():
    from launch import LaunchService
    from launch.actions import ExecuteProcess
    if len(sys.argv) < 2 or sys.argv[1] not in ('communication', 'camera'):
        raise SystemExit('Choose communication or camera, then ROS launch arguments.')
    if os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        raise SystemExit('Source env.sh: fault tests must use a simulation ROS domain, not domain 0.')
    root = Path(__file__).resolve().parents[2]
    spec = importlib.util.spec_from_file_location('gcs_fault_launch', root / 'sim/ros/pluto_swarm/launch/gcs.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    faults = ({'drone2': ['--stall', '3:5'], 'drone3': ['--comm-cut', '14']}
              if sys.argv[1] == 'communication' else {'drone4': ['--pose-blackout', '5:0.6,21:3']})

    def process(*args, **kwargs):
        cmd = kwargs.get('cmd', [])
        if '--name' in cmd and any(str(x).endswith('elq_sitl_link.py') for x in cmd):
            name = cmd[cmd.index('--name') + 1]
            kwargs['cmd'] = cmd + faults.get(name, [])
        return ExecuteProcess(*args, **kwargs)

    module.ExecuteProcess = process
    for key in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
        os.environ[key] = '1'
    os.environ.update(IGN_IP='127.0.0.1', GZ_IP='127.0.0.1')
    service = LaunchService(argv=sys.argv[2:])
    service.include_launch_description(module.generate_launch_description())
    return service.run()


if __name__ == '__main__':
    raise SystemExit(main())
