"""
MSP / ToF communication wrapper for Pluto (ws28py firmware).
"""

import re
import select
import struct
import threading
import time

from plutocontrol import Pluto

import config
from logger import log_event

# PlutoPilot.cpp sends "TOF <mm>" every 50 ms and
# "LASERS DOWN=<state> ALTINIT=<YES|NO>" once per second.
TOF_MM_PATTERN = re.compile(r"^TOF\s+(-?\d+)\b")
ATT_PATTERN = re.compile(r"^ATT\s+(-?\d+)\s+(-?\d+)\b")
LASER_STATUS_PATTERN = re.compile(r"^LASERS\s+DOWN=([A-Z]+).*?\bALTINIT=(YES|NO)\b")


class PlutoWithToF(Pluto):
    """Pluto subclass capturing ws28py's 'TOF <mm>' and 'LASERS ...' lines."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.tof_cm = None
        self.tof_last_update = None
        self.att_roll_deg = None
        self.att_pitch_deg = None
        self.att_last_update = None
        self.laser_down_state = None
        self.alt_init_ok = None
        self._tof_lock = threading.Lock()
        self._rx_lock = threading.Lock()

    @staticmethod
    def _looks_like_real_text(line: str) -> bool:
        if not line or len(line) < 2:
            return False
        if "$M>" in line or "$M<" in line:
            return False
        printable = sum(1 for ch in line if ch.isprintable())
        return (printable / len(line)) > 0.9

    def _parse_debug_line(self, line: str) -> None:
        m_tof = TOF_MM_PATTERN.match(line)
        if m_tof:
            mm = int(m_tof.group(1))
            if mm > 0:
                with self._tof_lock:
                    self.tof_cm = mm / 10.0
                    self.tof_last_update = time.time()
            return

        m_att = ATT_PATTERN.match(line)
        if m_att:
            roll_ddeg = int(m_att.group(1))
            pitch_ddeg = int(m_att.group(2))
            with self._tof_lock:
                first_att = self.att_last_update is None
                self.att_roll_deg = roll_ddeg / 10.0
                self.att_pitch_deg = pitch_ddeg / 10.0
                self.att_last_update = time.time()
            if first_att:
                log_event("ATT", f"Firmware ATT stream active (R={roll_ddeg/10.0:+.1f}deg P={pitch_ddeg/10.0:+.1f}deg)")
            return

        m_lasers = LASER_STATUS_PATTERN.match(line)
        if m_lasers:
            down_state, alt_init = m_lasers.group(1), m_lasers.group(2)
            with self._tof_lock:
                changed = (self.laser_down_state != down_state or self.alt_init_ok != (alt_init == "YES"))
                self.laser_down_state = down_state
                self.alt_init_ok = (alt_init == "YES")
            if changed:
                log_event("LASERS", f"DOWN={down_state} ALTINIT={alt_init}")

    def check_and_print_debug_msg(self, data: bytes) -> None:
        if config.RAW_DEBUG_DUMP and data:
            print(f"[RAW DEBUG BYTES] {data!r}")
        if not self.dev_mode_enabled or not data:
            return

        self.debug_buffer.extend(data)
        if len(self.debug_buffer) > 4096:
            self.debug_buffer = self.debug_buffer[-2048:]

        while True:
            idx_msp = self.debug_buffer.find(b"$D")
            idx_newline = self.debug_buffer.find(b"\n")

            if idx_msp != -1:
                if idx_newline != -1 and idx_newline < idx_msp:
                    line_data = self.debug_buffer[: idx_newline + 1]
                    line = line_data.decode("utf-8", errors="ignore").strip()
                    if line and not line.startswith("$") and self._looks_like_real_text(line):
                        self._parse_debug_line(line)
                    self.debug_buffer = self.debug_buffer[idx_newline + 1 :]
                    continue

                if idx_msp + 3 <= len(self.debug_buffer):
                    payload_size = self.debug_buffer[idx_msp + 2]
                    total_packet_size = 4 + payload_size
                    if idx_msp + total_packet_size <= len(self.debug_buffer):
                        payload = self.debug_buffer[idx_msp + 3 : idx_msp + 3 + payload_size]
                        debug_msg = payload.decode("utf-8", errors="ignore").strip()
                        if debug_msg and not debug_msg.startswith("~"):
                            self._parse_debug_line(debug_msg)
                        self.debug_buffer = self.debug_buffer[idx_msp + total_packet_size :]
                        continue
                    break
                break
            elif idx_newline != -1:
                line_data = self.debug_buffer[: idx_newline + 1]
                line = line_data.decode("utf-8", errors="ignore").strip()
                if line and not line.startswith("$M") and self._looks_like_real_text(line):
                    self._parse_debug_line(line)
                self.debug_buffer = self.debug_buffer[idx_newline + 1 :]
                continue
            break

    def get_tof_cm(self):
        with self._tof_lock:
            return self.tof_cm

    def get_tof_age(self):
        with self._tof_lock:
            if self.tof_last_update is None:
                return None
            return time.time() - self.tof_last_update

    def get_attitude(self):
        with self._tof_lock:
            return self.att_roll_deg, self.att_pitch_deg, self.att_last_update

    def drain_debug(self) -> None:
        """Non-blocking drain of incoming TCP bytes so TOF and ATT update at full 20 Hz."""
        if not getattr(self, "connected", False) or getattr(self, "client", None) is None:
            return
        if not self._rx_lock.acquire(blocking=False):
            return
        try:
            for _ in range(4):
                sock = getattr(self, "client", None)
                if sock is None:
                    break
                readable, _, _ = select.select([sock], [], [], 0.0)
                if not readable:
                    break
                if not self.receive_packet():
                    break
        except Exception:
            pass
        finally:
            self._rx_lock.release()

    def get_laser_status(self):
        with self._tof_lock:
            return self.laser_down_state, self.alt_init_ok

    def send_target_height_cm(self, height_cm: int) -> None:
        """Send MSP 227 (set_height) to ws28py firmware."""
        clamped = max(config.MIN_TARGET_ALTITUDE_CM, min(config.MAX_TARGET_ALTITUDE_CM, int(height_cm)))
        if hasattr(self, "set_height"):
            self.set_height(clamped)
            return
        # Fallback raw MSP 227 frame ($M< + len(4) + cmd(227) + int32_le + crc)
        # serial_msp.cpp requires dataSize == 4 and reads int32_t altHoldCm.
        payload = struct.pack("<i", clamped)
        crc = 4 ^ 227 ^ payload[0] ^ payload[1] ^ payload[2] ^ payload[3]
        pkt = b"$M<" + bytes([4, 227]) + payload + bytes([crc])
        with self._lock:
            if hasattr(self, "client") and self.client is not None:
                self.client.sendall(pkt)
