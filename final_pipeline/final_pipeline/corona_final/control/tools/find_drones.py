#!/usr/bin/env python3
import argparse
import concurrent.futures as cf
import socket
import subprocess

ap = argparse.ArgumentParser()
ap.add_argument('--net', default='192.168.0', help='first three numbers of the network')
ap.add_argument('--timeout', type=float, default=1.5)
a = ap.parse_args()


def probe(i):
    s = socket.socket()
    s.settimeout(a.timeout)
    try:
        s.connect((f'{a.net}.{i}', 23))
        s.close()
        return i
    except OSError:
        return None


with cf.ThreadPoolExecutor(128) as ex:
    found = [i for i in ex.map(probe, range(1, 255)) if i]
neigh = subprocess.run(['ip', 'neigh'], capture_output=True, text=True).stdout.split('\n')
for i in found:
    ip = f'{a.net}.{i}'
    mac = next((l.split('lladdr')[1].split()[0] for l in neigh if l.startswith(ip + ' ') and 'lladdr' in l), '?')
    print(f'{ip:16s} TCP 23 open   MAC {mac}' + ('   (Pluto)' if mac[:8] in ('2c:f4:32', 'c8:c9:a3') else ''))
print(f'{len(found)} found')
