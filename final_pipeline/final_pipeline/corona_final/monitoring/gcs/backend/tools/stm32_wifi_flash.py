#!/usr/bin/env python3
import argparse
import hashlib
import os
import socket
import sys
import time

FLASH = 0x08000000
PAGE = 2048
SETTINGS_PAGE = 126
ACK, NACK = 0x79, 0x1F


def log(m):
    print(time.strftime('%H:%M:%S'), m, flush=True)


class Link:
    def __init__(self, ip, port=23):
        self.s = socket.create_connection((ip, port), 5)
        self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.buf = b''

    def at(self, cmd, wait=0.6):
        self.s.sendall((cmd + '\r\n').encode())
        time.sleep(wait)
        out = self.drain()
        return out

    def drain(self, t=0.05):
        self.s.settimeout(t)
        out = b''
        try:
            while True:
                c = self.s.recv(4096)
                if not c:
                    break
                out += c
        except (socket.timeout, BlockingIOError):
            pass
        self.buf = b''
        return out

    def send(self, b):
        self.s.sendall(bytes(b))

    def read(self, n, timeout=2.0):
        end = time.time() + timeout
        while len(self.buf) < n:
            left = end - time.time()
            if left <= 0:
                raise TimeoutError(f'wanted {n} bytes, got {len(self.buf)}: {self.buf[:16].hex()}')
            self.s.settimeout(left)
            try:
                c = self.s.recv(4096)
            except socket.timeout:
                continue
            if not c:
                raise ConnectionError('ESP closed the connection')
            self.buf += c
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def ack(self, what, timeout=2.0):
        b = self.read(1, timeout)[0]
        if b != ACK:
            raise RuntimeError(f'{what}: got {b:#04x} instead of ACK')


def xor(bs):
    x = 0
    for b in bs:
        x ^= b
    return x


class Boot:
    def __init__(self, link):
        self.l = link

    def enter(self):
        r = self.l.at('+++AT BAUD 115200 8 E 1')
        if b'OK' not in r:
            raise RuntimeError(f'ESP did not take 8E1: {r!r}')
        self.l.at('+++AT GPIO13 1', 0.3)
        self.l.at('+++AT GPIO12 0', 0.3)
        self.l.at('+++AT GPIO12 1', 0.4)
        self.l.drain(0.2)
        for _ in range(5):
            self.l.send([0x7F])
            try:
                b = self.l.read(1, 1.0)[0]
            except TimeoutError:
                continue
            if b in (ACK, NACK):
                log(f'bootloader sync ({b:#04x})')
                return
        raise RuntimeError('no answer from the ROM bootloader')

    def cmd(self, c, timeout=2.0):
        self.l.send([c, c ^ 0xFF])
        self.l.ack(f'command {c:#04x}', timeout)

    def get(self):
        self.cmd(0x00)
        n = self.l.read(1)[0]
        d = self.l.read(n + 1)
        self.l.ack('GET end')
        return d[0], list(d[1:])

    def get_id(self):
        self.cmd(0x02)
        n = self.l.read(1)[0]
        d = self.l.read(n + 1)
        self.l.ack('GET ID end')
        return int.from_bytes(d, 'big')

    def addr(self, a):
        b = a.to_bytes(4, 'big')
        self.l.send(b + bytes([xor(b)]))
        self.l.ack(f'address {a:#010x}')

    def read_mem(self, a, n):
        self.cmd(0x11)
        self.addr(a)
        self.l.send([n - 1, (n - 1) ^ 0xFF])
        self.l.ack('read length')
        return self.l.read(n, 3.0)

    def read_all(self, a, n, label):
        out = b''
        t0 = time.time()
        while len(out) < n:
            k = min(256, n - len(out))
            for attempt in range(3):
                try:
                    out += self.read_mem(a + len(out), k)
                    break
                except (TimeoutError, RuntimeError) as e:
                    if attempt == 2:
                        raise
                    log(f'{label}: retry at {a + len(out):#010x} ({e})')
                    self.l.drain(0.3)
            if len(out) % 16384 == 0:
                log(f'{label} {len(out) // 1024} KB ({time.time() - t0:.0f} s)')
        return out

    def erase_pages(self, pages):
        self.cmd(0x44)
        p = len(pages) - 1
        body = p.to_bytes(2, 'big') + b''.join(x.to_bytes(2, 'big') for x in pages)
        self.l.send(body + bytes([xor(body)]))
        self.l.ack('extended erase', timeout=30.0)

    def write_mem(self, a, data):
        assert len(data) % 4 == 0 and 0 < len(data) <= 256
        self.cmd(0x31)
        self.addr(a)
        body = bytes([len(data) - 1]) + data
        self.l.send(body + bytes([xor(body)]))
        self.l.ack(f'write {a:#010x}', timeout=3.0)


def leave(link, start=True):
    try:
        link.at('+++AT GPIO13 0', 0.3)
        if start:
            link.at('+++AT GPIO12 0', 0.3)
            link.at('+++AT GPIO12 1', 0.3)
        r = link.at('+++AT BAUD 115200 8 N 1')
        log(f'ESP back to 8N1, BOOT0 low{", app started" if start else ""}: {r.strip()!r}')
    except Exception as e:
        log(f'!! could not restore the ESP ({e}): run  pluto_at.py --ip <ip> "+++AT BAUD 115200 8 N 1" "+++AT GPIO13 0"')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ip', required=True)
    ap.add_argument('action', choices=['probe', 'backup', 'write'])
    ap.add_argument('file', nargs='?')
    ap.add_argument('--backup-dir', default=os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', '..', 'logs', 'runtime', 'fw_backups')))
    ap.add_argument('--settings', help='write: ALSO restore the settings page (page 126) from this full 256 KB backup '
                    '(e.g. the drone\'s own backup from the same firmware generation). Default: settings page kept.')
    a = ap.parse_args()

    link = Link(a.ip)
    b = Boot(link)
    ok = False
    try:
        b.enter()
        ver, cmds = b.get()
        pid = b.get_id()
        log(f'bootloader v{ver >> 4}.{ver & 15}, chip id {pid:#06x}, commands {" ".join(f"{c:02x}" for c in cmds)}')
        if pid not in (0x422, 0x438, 0x439, 0x446):
            raise RuntimeError(f'unexpected chip id {pid:#x} (STM32F303 is 0x422)')
        if a.action == 'probe':
            d = b.read_all(FLASH, 256, 'probe')
            sp, rv = int.from_bytes(d[:4], 'little'), int.from_bytes(d[4:8], 'little')
            log(f'vector table: SP {sp:#010x} reset {rv:#010x}')
            st = b.read_all(FLASH + SETTINGS_PAGE * PAGE, 16, 'settings')
            log(f'settings page: version {st[0]}, first bytes {st[:8].hex()}')
            ok = True
            return
        stamp = time.strftime('%Y%m%d_%H%M%S')
        if a.action == 'backup':
            img = b.read_all(FLASH, 256 * 1024, 'backup')
            open(a.file, 'wb').write(img)
            log(f'saved {a.file} sha256 {hashlib.sha256(img).hexdigest()[:16]}')
            ok = True
            return
        prog = open(a.file, 'rb').read()
        prog += b'\xff' * (-len(prog) % 4)
        npages = -(-len(prog) // PAGE)
        if npages > SETTINGS_PAGE:
            raise RuntimeError(f'{a.file} reaches the settings page ({npages} pages)')
        img = b.read_all(FLASH, 256 * 1024, 'backup')
        bk = os.path.join(a.backup_dir, f'2026_pluto_drone_backup_{stamp}.bin')
        open(bk, 'wb').write(img)
        log(f'backup {bk} sha256 {hashlib.sha256(img).hexdigest()[:16]}, settings version {img[SETTINGS_PAGE * PAGE]}')
        log(f'erasing pages 0-{npages - 1} ({npages * 2} KB); settings page {SETTINGS_PAGE} kept')
        b.erase_pages(list(range(npages)))
        t0 = time.time()
        for off in range(0, len(prog), 256):
            chunk = prog[off:off + 256]
            if chunk == b'\xff' * len(chunk):
                continue
            for attempt in range(3):
                try:
                    b.write_mem(FLASH + off, chunk)
                    break
                except (TimeoutError, RuntimeError) as e:
                    if attempt == 2:
                        raise
                    log(f'write retry at {FLASH + off:#010x} ({e})')
                    link.drain(0.3)
            if off % 16384 == 0:
                log(f'written {off // 1024} KB ({time.time() - t0:.0f} s)')
        want_st = img[SETTINGS_PAGE * PAGE:(SETTINGS_PAGE + 1) * PAGE]
        if a.settings:
            full = open(a.settings, 'rb').read()
            if len(full) != 256 * 1024:
                raise RuntimeError(f'--settings needs a full 256 KB backup, {a.settings} has {len(full)} B')
            want_st = full[SETTINGS_PAGE * PAGE:(SETTINGS_PAGE + 1) * PAGE]
            log(f'restoring settings page {SETTINGS_PAGE} from {a.settings} (version {want_st[0]})')
            b.erase_pages([SETTINGS_PAGE])
            for off in range(0, PAGE, 256):
                chunk = want_st[off:off + 256]
                if chunk != b'\xff' * len(chunk):
                    b.write_mem(FLASH + SETTINGS_PAGE * PAGE + off, chunk)
        rb = b.read_all(FLASH, len(prog), 'verify')
        st = b.read_all(FLASH + SETTINGS_PAGE * PAGE, PAGE, 'settings')
        v1 = rb == prog
        v2 = st == want_st
        log(f'VERIFY program {v1} | settings page {"restored" if a.settings else "unchanged"} {v2} | version {st[0]}')
        if not (v1 and v2):
            raise RuntimeError('verify failed: the drone stays in the bootloader; flash again or restore ' + bk)
        ok = True
    finally:
        leave(link, start=ok or a.action in ('probe', 'backup'))
        link.s.close()
    log('done')


if __name__ == '__main__':
    try:
        main()
    except Exception as e:
        log(f'FAILED: {e}')
        sys.exit(1)
