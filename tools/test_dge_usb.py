#!/usr/bin/env python3
"""Standalone serial verification tool for DM-MC02 DGE_hero binary protocol (UART7 / USB CDC).

Stdlib-only Python 3. Verifies:
  - 0xAA (10 B) IMU quaternion frames, norm error, Hz rate, and DGE_hero YPR
  - 0xBB (9 B) standard status frames and 0xBC (16 B, CRC8) extended status frames
  - Optional safe 0xCC (8 B) or 0xCD (14 B, CRC8) downlink test commands
"""
from __future__ import annotations

import argparse
import glob
import math
import os
import select
import struct
import sys
import termios
import time
from typing import List, Optional, Tuple

CRC8_TABLE = [
    0x00, 0x5E, 0xBC, 0xE2, 0x61, 0x3F, 0xDD, 0x83, 0xC2, 0x9C, 0x7E, 0x20, 0xA3, 0xFD, 0x1F, 0x41,
    0x9D, 0xC3, 0x21, 0x7F, 0xFC, 0xA2, 0x40, 0x1E, 0x5F, 0x01, 0xE3, 0xBD, 0x3E, 0x60, 0x82, 0xDC,
    0x23, 0x7D, 0x9F, 0xC1, 0x42, 0x1C, 0xFE, 0xA0, 0xE1, 0xBF, 0x5D, 0x03, 0x80, 0xDE, 0x3C, 0x62,
    0xBE, 0xE0, 0x02, 0x5C, 0xDF, 0x81, 0x63, 0x3D, 0x7C, 0x22, 0xC0, 0x9E, 0x1D, 0x43, 0xA1, 0xFF,
    0x46, 0x18, 0xFA, 0xA4, 0x27, 0x79, 0x9B, 0xC5, 0x84, 0xDA, 0x38, 0x66, 0xE5, 0xBB, 0x59, 0x07,
    0xDB, 0x85, 0x67, 0x39, 0xBA, 0xE4, 0x06, 0x58, 0x19, 0x47, 0xA5, 0xFB, 0x78, 0x26, 0xC4, 0x9A,
    0x65, 0x3B, 0xD9, 0x87, 0x04, 0x5A, 0xB8, 0xE6, 0xA7, 0xF9, 0x1B, 0x45, 0xC6, 0x98, 0x7A, 0x24,
    0xF8, 0xA6, 0x44, 0x1A, 0x99, 0xC7, 0x25, 0x7B, 0x3A, 0x64, 0x86, 0xD8, 0x5B, 0x05, 0xE7, 0xB9,
    0x8C, 0xD2, 0x30, 0x6E, 0xED, 0xB3, 0x51, 0x0F, 0x4E, 0x10, 0xF2, 0xAC, 0x2F, 0x71, 0x93, 0xCD,
    0x11, 0x4F, 0xAD, 0xF3, 0x70, 0x2E, 0xCC, 0x92, 0xD3, 0x8D, 0x6F, 0x31, 0xB2, 0xEC, 0x0E, 0x50,
    0xAF, 0xF1, 0x13, 0x4D, 0xCE, 0x90, 0x72, 0x2C, 0x6D, 0x33, 0xD1, 0x8F, 0x0C, 0x52, 0xB0, 0xEE,
    0x32, 0x6C, 0x8E, 0xD0, 0x53, 0x0D, 0xEF, 0xB1, 0xF0, 0xAE, 0x4C, 0x12, 0x91, 0xCF, 0x2D, 0x73,
    0xCA, 0x94, 0x76, 0x28, 0xAB, 0xF5, 0x17, 0x49, 0x08, 0x56, 0xB4, 0xEA, 0x69, 0x37, 0xD5, 0x8B,
    0x57, 0x09, 0xEB, 0xB5, 0x36, 0x68, 0x8A, 0xD4, 0x95, 0xCB, 0x29, 0x77, 0xF4, 0xAA, 0x48, 0x16,
    0xE9, 0xB7, 0x55, 0x0B, 0x88, 0xD6, 0x34, 0x6A, 0x2B, 0x75, 0x97, 0xC9, 0x4A, 0x14, 0xF6, 0xA8,
    0x74, 0x2A, 0xC8, 0x96, 0x15, 0x4B, 0xA9, 0xF7, 0xB6, 0xE8, 0x0A, 0x54, 0xD7, 0x89, 0x6B, 0x35,
]


def crc8(data: bytes) -> int:
    c = 0xFF
    for b in data:
        c = CRC8_TABLE[c ^ b]
    return c


def quat_to_ypr_deg(w: float, x: float, y: float, z: float) -> Tuple[float, float, float]:
    """Match ZYX extrinsic Euler (yaw, pitch, roll) used by DGE_hero."""
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    k = 180.0 / math.pi
    return yaw * k, pitch * k, roll * k


def pack_cmd_cc(control: bool, shoot: bool, yaw_rad: float, pitch_rad: float) -> bytes:
    y = max(-32767, min(32767, int(round(yaw_rad * 10000.0))))
    p = max(-32767, min(32767, int(round(pitch_rad * 10000.0))))
    return struct.pack("<BBBhhB", 0xCC, int(control), int(shoot), y, p, 0xEE)


def pack_cmd_cd(control: bool, shoot: bool, seq: int, yaw_rad: float, pitch_rad: float,
                yaw_vel: float = 0.0, pitch_vel: float = 0.0) -> bytes:
    y = max(-32767, min(32767, int(round(yaw_rad * 10000.0))))
    p = max(-32767, min(32767, int(round(pitch_rad * 10000.0))))
    yv = max(-32767, min(32767, int(round(yaw_vel * 1000.0))))
    pv = max(-32767, min(32767, int(round(pitch_vel * 1000.0))))
    body = struct.pack("<BBBBhhhh", 0xCD, int(control), int(shoot), seq & 0xFF, y, p, yv, pv)
    return body + bytes([crc8(body), 0xEE])


def auto_find_port() -> Optional[str]:
    if os.path.exists("/dev/gimbal"):
        return "/dev/gimbal"
    skip = ("powerdebugger", "cmsis-dap", "daplink", "st-link", "stlink", "jlink")
    for port in sorted(glob.glob("/dev/ttyACM*")):
        meta = ""
        for rel in ("device/../product", "device/../manufacturer"):
            p = f"/sys/class/tty/{os.path.basename(port)}/{rel}"
            if os.path.exists(p):
                try:
                    meta += " " + open(p, encoding="utf-8", errors="ignore").read().lower()
                except OSError:
                    pass
        if not any(t in meta for t in skip):
            return port
    for port in sorted(glob.glob("/dev/ttyUSB*")):
        return port
    return None


def open_serial(port: str, baud: int) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    speed = getattr(termios, f"B{baud}", termios.B115200)
    attrs[4] = speed
    attrs[5] = speed
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def main() -> int:
    ap = argparse.ArgumentParser(description="Verify DM-MC02 DGE_hero binary protocol (UART7/USB-TTL or USB CDC)")
    ap.add_argument("--port", default=None, help="Serial device (default: /dev/gimbal, first non-debugger /dev/ttyACM*, or /dev/ttyUSB*)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--duration", type=float, default=3.0)
    ap.add_argument("--send-zero", action="store_true", help="Send safe control=0 heartbeat frames at 50 Hz")
    ap.add_argument("--send-target", nargs=2, type=float, metavar=("YAW_DEG", "PITCH_DEG"),
                    help="Send control=1 target angles (DGE_hero frame: yaw CCW+, pitch UP-)")
    ap.add_argument("--ext", action="store_true", help="Use 0xCD extended CRC8 downlink frames")
    args = ap.parse_args()

    port = args.port or auto_find_port()
    if not port:
        print("[ERR] 未找到 DM-MC02 视觉串口 (请指定 --port /dev/ttyUSBx 或 /dev/ttyACMx)", file=sys.stderr)
        return 2

    fd = open_serial(port, args.baud)
    buf = bytearray()
    aa_cnt = bb_cnt = bc_cnt = bad_cnt = 0
    last_q = None
    last_norm_err = 0.0
    last_st = None
    tx_cnt = 0
    seq = 0
    t0 = time.monotonic()
    last_tx = 0.0
    last_print = 0.0

    try:
        while time.monotonic() - t0 < args.duration:
            now = time.monotonic()
            if (args.send_zero or args.send_target) and (now - last_tx >= 0.02):
                if args.send_target:
                    pkt = (pack_cmd_cd(True, False, seq, math.radians(args.send_target[0]), math.radians(args.send_target[1]))
                           if args.ext else
                           pack_cmd_cc(True, False, math.radians(args.send_target[0]), math.radians(args.send_target[1])))
                else:
                    pkt = pack_cmd_cd(False, False, seq, 0.0, 0.0) if args.ext else pack_cmd_cc(False, False, 0.0, 0.0)
                os.write(fd, pkt)
                tx_cnt += 1
                seq = (seq + 1) & 0xFF
                last_tx = now

            r, _, _ = select.select([fd], [], [], 0.01)
            if r:
                chunk = os.read(fd, 4096)
                if chunk:
                    buf.extend(chunk)

            while buf:
                hdr = buf[0]
                if hdr == 0xAA:
                    if len(buf) < 10:
                        break
                    if buf[9] == 0xDD:
                        _, wi, xi, yi, zi, _ = struct.unpack("<BhhhhB", buf[:10])
                        q = (wi / 10000.0, xi / 10000.0, yi / 10000.0, zi / 10000.0)
                        last_q = q
                        last_norm_err = abs(sum(v * v for v in q) - 1.0)
                        aa_cnt += 1
                        del buf[:10]
                    else:
                        bad_cnt += 1
                        del buf[:1]
                elif hdr == 0xBB:
                    if len(buf) < 9:
                        break
                    _, spd, mode, sm, ft = struct.unpack("<Bhhhh", buf[:9])
                    last_st = f"0xBB mode={mode} speed={spd/100.0:.2f}m/s ft={ft/10000.0:.3f}rad"
                    bb_cnt += 1
                    del buf[:9]
                elif hdr == 0xBC:
                    if len(buf) < 16:
                        break
                    if buf[15] == 0xEE and crc8(bytes(buf[:14])) == buf[14]:
                        _, spd, mode, srdy, scnt, vx, vy, ft, _, _, _ = struct.unpack("<BhBBHhhhBBB", buf[:16])
                        last_st = f"0xBC mode={mode} speed={spd/100.0:.2f}m/s ready={srdy} shots={scnt} v=({vx/1000.0:.2f},{vy/1000.0:.2f})"
                        bc_cnt += 1
                        del buf[:16]
                    else:
                        bad_cnt += 1
                        del buf[:1]
                else:
                    bad_cnt += 1
                    del buf[:1]

            if now - last_print >= 0.5 and last_q is not None:
                y, p, r_deg = quat_to_ypr_deg(*last_q)
                print(f"[{now-t0:4.2f}s] AA={aa_cnt} BB={bb_cnt} BC={bc_cnt} bad={bad_cnt} tx={tx_cnt} | "
                      f"DGE YPR=({y:+.2f},{p:+.2f},{r_deg:+.2f})° norm_err={last_norm_err:.4f} | {last_st or 'waiting status'}")
                last_print = now
    finally:
        os.close(fd)

    dt = max(time.monotonic() - t0, 1e-6)
    print(f"SUMMARY port={port} dt={dt:.2f}s AA={aa_cnt} ({aa_cnt/dt:.1f}Hz) BB={bb_cnt} ({bb_cnt/dt:.1f}Hz) BC={bc_cnt} ({bc_cnt/dt:.1f}Hz) bad={bad_cnt} tx={tx_cnt}")
    return 0 if (aa_cnt > 0 and (bb_cnt > 0 or bc_cnt > 0)) else 1


if __name__ == "__main__":
    raise SystemExit(main())
