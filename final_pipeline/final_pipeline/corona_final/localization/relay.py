#!/usr/bin/env python3
import argparse
import json
import os
from pathlib import Path
import socket
import subprocess
import time


def usb_address():
    links = json.loads(subprocess.check_output(['ip', '-j', '-4', 'addr'], text=True))
    for prefixes in (('enx', 'usb'), ('enp',)):
        for link in links:
            if link['ifname'].startswith(prefixes):
                for address in link.get('addr_info', []):
                    if address.get('scope') == 'global':
                        return address.get('broadcast') or address['local']
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bind-ip', default='')
    ap.add_argument('--port', type=int, default=8766)
    a = ap.parse_args()
    logs = Path(os.environ.get('PLUTO_LOGS') or Path(__file__).resolve().parents[1] / 'logs' / 'runtime')
    status = Path(os.environ.get('PLUTO_RELAY_STATUS') or logs / 'camera' / 'relay_status.json').expanduser()
    status.parent.mkdir(parents=True, exist_ok=True)
    incoming = None
    bound = None
    checked = 0
    packets = 0
    last_packet = None
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    while True:
        now = time.time()
        if now - checked >= 1:
            ip = a.bind_ip or usb_address()
            if ip != bound or (ip and incoming is None):
                if incoming:
                    incoming.close()
                incoming = None
                bound = ip
                if ip:
                    try:
                        incoming = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                        incoming.bind((ip, a.port))
                        incoming.settimeout(.2)
                        print(f'relay: {ip}:{a.port} -> 127.0.0.1:{a.port}', flush=True)
                    except OSError as e:
                        incoming.close(); incoming = None
                        print(f'relay waiting: {e}', flush=True)
            tmp = status.with_suffix('.tmp')
            tmp.write_text(json.dumps(dict(updated=now, ip=bound, port=a.port,
                listening=incoming is not None, packets=packets, last_packet=last_packet)))
            tmp.replace(status)
            checked = now
        if incoming is None:
            time.sleep(.2)
            continue
        try:
            packet, _ = incoming.recvfrom(65536)
        except socket.timeout:
            continue
        except OSError:
            incoming.close(); incoming = None
            continue
        out.sendto(packet, ('127.0.0.1', a.port))
        packets += 1
        last_packet = time.time()


if __name__ == '__main__':
    main()
