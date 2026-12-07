#!/usr/bin/env python3
"""Bluetooth/USB friction wheel & ESC swap tuner and profile manager.

Supports JDY-31-SPP Bluetooth (default) and USB CDC serial consoles on
`friction_bench`:
  1. Per-wheel health & direction verification (`600 RPM` spin check).
  2. Single-wheel inertia/friction ratio identification (`2000 -> 4500 RPM` +
     coast-down) to compute physics-scaled baseline Kp/Ki gains.
  3. Bounded closed-loop Kp/Ki sweep + high-RPM damped fallback verification
     scored from 1-kHz `flog` windows, with IEEE-754 CRC32 `param read` check.
  4. Multi-wheel simultaneous consistency test across selected wheels.
  5. JSON hardware profile archive (`tools/friction/profiles/`) and safe
     partial writeback to `application/friction_bench/friction_config.h`.
"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import re
import select
import shutil
import socket
import statistics
import struct
import subprocess
import sys
import time
import zlib
from typing import Protocol


DEFAULT_BT_MAC = "20:26:41:ED:CC:57"
DEFAULT_BT_CHANNEL = 1

KP_HARD_MIN = 0.3
KP_HARD_MAX = 12.0
KP_SEARCH_MIN = 0.5
KP_SEARCH_MAX = 8.0
KI_HARD_MIN = 0.0
KI_HARD_MAX = 3.0
KI_SEARCH_MIN = 0.05
KI_SEARCH_MAX = 2.0
CURRENT_HARD_MIN = 2000.0
CURRENT_HARD_MAX = 14000.0
RPM_HARD_MAX = 7000.0

KEEPALIVE_PERIOD_S = 0.10
FLOG_POLL_PERIOD_S = 0.15

REPO_ROOT = Path(__file__).resolve().parents[2]
PROFILES_DIR = Path(__file__).resolve().parent / "profiles"
FRICTION_CONFIG_H = REPO_ROOT / "application" / "friction_bench" / "friction_config.h"
LOGS_DIR = REPO_ROOT / "logs"

PITCH_CTRL_RE = re.compile(
    r"^PITCH_CTRL,state=(\w+),en=(\d+),usb_mode=(\d+),target_mrad=(-?\d+),"
    r"torque_mNm=(-?\d+),grav_mNm=(-?\d+),fault=0x([0-9a-fA-F]+),"
)
PARAM_SNAP_RE = re.compile(r"^PARAM SNAP revision=(\d+) count=(\d+) crc=([0-9a-fA-F]{8})$")
PARAM_VAL_RE = re.compile(r"^PARAM VALUE index=(\d+) bits=([0-9a-fA-F]{8})$")
PARAM_END_RE = re.compile(r"^PARAM END revision=(\d+) crc=([0-9a-fA-F]{8})$")
TEMP_DETAIL_RE = re.compile(r"^\[F([123])反馈\].*?温度(\d+)℃")
CAN_DETAIL_RE = re.compile(r"^\[CAN(\d+)\]\s*([^；]+)；发送错误计数(\d+)，接收错误计数(\d+)")
FRCMD_QUEUED_RE = re.compile(r"^FRCMD,\d+,\d+,QUEUED,(pid|ramp)\b")


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class ConsoleTransport(Protocol):
    def send(self, text: str) -> None: ...
    def poll_lines(self, wait_s: float = 0.02) -> list[str]: ...
    def close(self) -> None: ...


class BluetoothTransport:
    """Line-buffered RFCOMM transport keeping a 2.0 s TX timeout and select() RX."""

    def __init__(self, mac: str = DEFAULT_BT_MAC, channel: int = DEFAULT_BT_CHANNEL,
                 log_path: Path | None = None) -> None:
        self.mac = mac
        self.channel = channel
        self.sock: socket.socket | None = None
        self.rx_buf = bytearray()
        self.raw_file = log_path.open("w", encoding="utf-8") if log_path else None
        self._connect()

    def _connect(self) -> None:
        last_exc: Exception | None = None
        for attempt in range(3):
            if attempt > 0:
                time.sleep(3.0)
            sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
            sock.settimeout(12.0)
            try:
                sock.connect((self.mac, self.channel))
                sock.settimeout(2.0)
                self.sock = sock
                self.rx_buf.clear()
                return
            except OSError as exc:
                last_exc = exc
                try:
                    sock.close()
                except OSError:
                    pass
                print(f"[BT] connect retry {attempt + 1}/3 ({exc})", flush=True)
        assert last_exc is not None
        raise last_exc

    def send(self, text: str) -> None:
        if self.sock is None:
            raise OSError("Bluetooth socket closed")
        self.sock.sendall(text.encode("ascii"))

    def poll_lines(self, wait_s: float = 0.02) -> list[str]:
        if self.sock is None:
            return []
        ready, _, _ = select.select([self.sock], [], [], wait_s)
        if ready:
            data = self.sock.recv(4096)
            if not data:
                raise OSError("Bluetooth disconnected")
            self.rx_buf.extend(data)
        lines: list[str] = []
        while b"\n" in self.rx_buf:
            raw_line, _, rest = self.rx_buf.partition(b"\n")
            self.rx_buf[:] = rest
            line = raw_line.decode("utf-8", errors="replace").strip()
            if line:
                lines.append(line)
                if self.raw_file is not None:
                    self.raw_file.write(line + "\n")
        if lines and self.raw_file is not None:
            self.raw_file.flush()
        return lines

    def close(self) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
        if self.raw_file is not None:
            self.raw_file.close()
            self.raw_file = None


class SerialTransport:
    """Optional USB CDC serial transport using lazy pyserial import."""

    def __init__(self, port: str = "/dev/ttyACM0", baud: int = 115200,
                 log_path: Path | None = None) -> None:
        import serial  # type: ignore

        self.ser = serial.Serial(port, baud, timeout=0.02)
        self.ser.dtr = True
        time.sleep(0.25)
        self.ser.reset_input_buffer()
        self.rx_buf = bytearray()
        self.raw_file = log_path.open("w", encoding="utf-8") if log_path else None

    def send(self, text: str) -> None:
        self.ser.write(text.encode("ascii"))

    def poll_lines(self, wait_s: float = 0.02) -> list[str]:
        deadline = time.monotonic() + max(0.0, wait_s)
        while True:
            chunk = self.ser.read(4096)
            if chunk:
                self.rx_buf.extend(chunk)
                break
            if time.monotonic() >= deadline:
                break
            time.sleep(min(0.005, max(0.001, deadline - time.monotonic())))
        lines: list[str] = []
        while b"\n" in self.rx_buf:
            raw_line, _, rest = self.rx_buf.partition(b"\n")
            self.rx_buf[:] = rest
            line = raw_line.decode("utf-8", errors="replace").strip()
            if line:
                lines.append(line)
                if self.raw_file is not None:
                    self.raw_file.write(line + "\n")
        if lines and self.raw_file is not None:
            self.raw_file.flush()
        return lines

    def close(self) -> None:
        try:
            self.ser.close()
        except Exception:
            pass
        if self.raw_file is not None:
            self.raw_file.close()
            self.raw_file = None


def parse_flog1(line: str) -> dict | None:
    if not line.startswith("FLOG1,"):
        return None
    p = line.split(",")
    if len(p) < 28:
        return None
    try:
        return {
            "seq": int(p[1]),
            "ms": int(p[2]),
            "samples": int(p[3]),
            "rc_online": int(p[4]),
            "tgt_rpm": int(p[8]),
            "online_mask": int(p[9]),
            "en_mask": int(p[10]),
            "ready_mask": int(p[11]),
            "fault": int(p[12]),
            "rpm": [int(p[13]), int(p[14]), int(p[15])],
            "min_rpm": [int(p[16]), int(p[17]), int(p[18])],
            "max_rpm": [int(p[19]), int(p[20]), int(p[21])],
            "iqpk": [int(p[22]), int(p[23]), int(p[24])],
            "sat_ms": [int(p[25]), int(p[26]), int(p[27])],
        }
    except ValueError:
        return None


def parse_flog2(line: str) -> dict | None:
    if not line.startswith("FLOG2,"):
        return None
    p = line.split(",")
    if len(p) < 20:
        return None
    try:
        return {
            "seq": int(p[1]),
            "f_state": int(p[2]),
            "f_fault": int(p[3]),
            "indexes": int(p[4]),
            "f_temp_c": int(p[8]),
            "p_state": int(p[12]),
            "p_fault": int(p[13]),
            "p_ang_mrad": int(p[15]),
            "p_temp_c": int(p[19]),
        }
    except ValueError:
        return None


def param_crc32(values: list[float]) -> int:
    payload = struct.pack(f"<{len(values)}f", *values)
    return zlib.crc32(payload) & 0xFFFFFFFF


def parse_param_snapshot(lines: list[str]) -> dict | None:
    snap_rev: int | None = None
    snap_count: int | None = None
    snap_crc: int | None = None
    bits_map: dict[int, int] = {}
    end_ok = False

    for line in lines:
        m = PARAM_SNAP_RE.match(line)
        if m:
            snap_rev = int(m.group(1))
            snap_count = int(m.group(2))
            snap_crc = int(m.group(3), 16)
            bits_map.clear()
            end_ok = False
            continue
        m = PARAM_VAL_RE.match(line)
        if m and snap_rev is not None:
            bits_map[int(m.group(1))] = int(m.group(2), 16)
            continue
        m = PARAM_END_RE.match(line)
        if m and snap_rev is not None:
            end_rev = int(m.group(1))
            end_crc = int(m.group(2), 16)
            if end_rev == snap_rev and end_crc == snap_crc:
                end_ok = True
                break

    if not end_ok or snap_rev is None or snap_count is None or snap_crc is None:
        return None
    if snap_count <= 0 or len(bits_map) != snap_count or any(i not in bits_map for i in range(snap_count)):
        return None

    values = [struct.unpack("<f", struct.pack("<I", bits_map[i]))[0] for i in range(snap_count)]
    if any(not math.isfinite(v) for v in values):
        return None
    if param_crc32(values) != snap_crc:
        return None
    return {"revision": snap_rev, "count": snap_count, "crc": snap_crc, "values": values}


def parse_status_detail(lines: list[str]) -> dict:
    temps: dict[int, int] = {}
    can: dict[int, dict] = {}
    for line in lines:
        m = TEMP_DETAIL_RE.match(line)
        if m:
            temps[int(m.group(1))] = int(m.group(2))
            continue
        m = CAN_DETAIL_RE.match(line)
        if m:
            can[int(m.group(1))] = {
                "state": m.group(2).strip(),
                "tec": int(m.group(3)),
                "rec": int(m.group(4)),
            }
    return {"temps": temps, "can": can}


def parse_pitch_ctrl(lines: list[str]) -> dict | None:
    latest = None
    for line in lines:
        m = PITCH_CTRL_RE.match(line)
        if m:
            latest = {
                "state": m.group(1),
                "en": int(m.group(2)),
                "usb_mode": int(m.group(3)),
                "target_mrad": int(m.group(4)),
                "torque_mNm": int(m.group(5)),
                "fault_hex": m.group(7),
            }
    return latest


def estimate_wheel_model(
    ramp_windows: list[dict],
    ss_low_iq: float | None,
    ss_high_iq: float | None,
    coast_windows: list[dict],
    wheel_idx: int,
) -> dict:
    """Estimate first-order flywheel dynamics dw/dt = alpha * iq - coast_decel."""
    coast_rates: list[float] = []
    for a, b in zip(coast_windows, coast_windows[1:]):
        dt_s = (b["ms"] - a["ms"]) * 0.001
        if dt_s <= 0.02 or b["samples"] <= 0:
            continue
        w_a = a["rpm"][wheel_idx]
        w_b = b["rpm"][wheel_idx]
        if w_a > 600 and w_b > 200 and w_a > w_b:
            coast_rates.append((w_a - w_b) / dt_s)
    coast_decel = statistics.median(coast_rates) if coast_rates else 350.0

    iq_mid = 300.0
    if ss_low_iq is not None and ss_high_iq is not None:
        iq_mid = max(50.0, 0.5 * (abs(ss_low_iq) + abs(ss_high_iq)))
    elif ss_high_iq is not None:
        iq_mid = max(50.0, abs(ss_high_iq))

    alphas: list[float] = []
    for a, b in zip(ramp_windows, ramp_windows[1:]):
        dt_s = (b["ms"] - a["ms"]) * 0.001
        if dt_s <= 0.02 or b["samples"] <= 0:
            continue
        accel = (b["rpm"][wheel_idx] - a["rpm"][wheel_idx]) / dt_s
        if accel < 400.0:
            continue
        iq_net = max(150.0, b["iqpk"][wheel_idx] - 0.5 * iq_mid)
        alphas.append((accel + coast_decel) / iq_net)

    if alphas:
        alpha = clamp(statistics.median(alphas), 0.5, 25.0)
        quality = "measured" if len(alphas) >= 2 else "coarse"
    else:
        alpha = 4.0
        quality = "fallback"

    return {
        "alpha_rpm_s_per_raw": round(alpha, 3),
        "coast_decel_rpm_s": round(coast_decel, 1),
        "ss_low_iq": round(ss_low_iq, 1) if ss_low_iq is not None else None,
        "ss_high_iq": round(ss_high_iq, 1) if ss_high_iq is not None else None,
        "ramp_points": len(alphas),
        "quality": quality,
    }


def compute_baseline_pid(
    alpha_rpm_s_per_raw: float,
    target_bw_rad_s: float = 70.0,
    ki_ratio: float = 0.14,
) -> tuple[float, float]:
    """Scale Kp inversely with plant gain alpha using firmware's 6*rpm deg/s error."""
    alpha = max(0.5, alpha_rpm_s_per_raw)
    kp0 = clamp(target_bw_rad_s / (6.0 * alpha), 0.6, 6.5)
    ki0 = clamp(ki_ratio * kp0, 0.08, 1.8)
    return round(kp0, 2), round(ki0, 2)


def score_flog_trial(
    windows: list[dict],
    wheel_idx: int,
    target_rpm: float,
    tail_count: int = 4,
) -> dict:
    """Score a single-wheel step response trial using 1-kHz flog aggregates."""
    bit = 1 << wheel_idx
    valid = [w for w in windows if w["samples"] > 0]
    if len(valid) < max(3, tail_count):
        return {"ok": False, "reason": f"insufficient_windows({len(valid)})", "score": 1e9}

    for w in valid:
        if w["fault"] != 0:
            return {"ok": False, "reason": f"fault({w['fault']})", "score": 1e9}
        if w["min_rpm"][wheel_idx] < -200:
            return {"ok": False, "reason": f"reversed({w['min_rpm'][wheel_idx]})", "score": 1e9}

    tail = valid[-tail_count:]
    tail_ready_ratio = sum(1 for w in tail if (w["ready_mask"] & bit) != 0) / len(tail)
    if tail_ready_ratio == 0.0:
        return {"ok": False, "reason": "not_ready_in_tail", "score": 1e9}

    overshoot = max(0.0, max(w["max_rpm"][wheel_idx] for w in valid) - target_rpm)
    if overshoot > 350.0:
        return {"ok": False, "reason": f"overshoot({overshoot:.0f})", "score": 1e9}

    tail_pk2pk = float(max(w["max_rpm"][wheel_idx] for w in tail) - min(w["min_rpm"][wheel_idx] for w in tail))
    if tail_pk2pk > 250.0:
        return {"ok": False, "reason": f"oscillation_pk2pk({tail_pk2pk:.0f})", "score": 1e9}

    tail_sat_ms = sum(w["sat_ms"][wheel_idx] for w in tail)
    if tail_sat_ms > 20:
        return {"ok": False, "reason": f"tail_saturated({tail_sat_ms}ms)", "score": 1e9}

    tail_bias = statistics.mean(w["rpm"][wheel_idx] for w in tail) - target_rpm
    tail_iqpk_max = max(w["iqpk"][wheel_idx] for w in tail)
    total_sat_ms = sum(w["sat_ms"][wheel_idx] for w in valid)

    t_start_ms = valid[0]["ms"]
    settle_idx: int | None = None
    for idx in range(len(valid)):
        if all((w["ready_mask"] & bit) != 0 for w in valid[idx:]):
            settle_idx = idx
            break
    settle_s = (valid[settle_idx]["ms"] - t_start_ms) * 0.001 if settle_idx is not None else 5.0

    score = (
        tail_pk2pk / 45.0
        + abs(tail_bias) / 20.0
        + overshoot / 40.0
        + tail_iqpk_max / 1200.0
        + total_sat_ms / 40.0
        + settle_s / 3.0
    )
    return {
        "ok": True,
        "windows": len(valid),
        "tail_pk2pk": round(tail_pk2pk, 1),
        "tail_bias": round(tail_bias, 1),
        "overshoot": round(overshoot, 1),
        "tail_iqpk_max": int(tail_iqpk_max),
        "tail_sat_ms": int(tail_sat_ms),
        "total_sat_ms": int(total_sat_ms),
        "settle_s": round(settle_s, 2),
        "tail_ready_ratio": round(tail_ready_ratio, 2),
        "score": round(score, 4),
    }


def load_profile(name: str, profiles_dir: Path = PROFILES_DIR) -> dict:
    path = Path(name)
    if not path.exists():
        path = profiles_dir / (name if name.endswith(".json") else f"{name}.json")
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("schema") != "friction-wheel-profile/1" or "wheels" not in data:
        raise ValueError(f"Invalid profile schema in {path}")
    return data


def save_profile(
    name: str,
    wheels_data: dict[int, dict],
    notes: str = "",
    profiles_dir: Path = PROFILES_DIR,
) -> Path:
    profiles_dir.mkdir(parents=True, exist_ok=True)
    safe_name = re.sub(r"[^A-Za-z0-9_.-]", "_", name.strip())
    if not safe_name:
        raise ValueError("Empty profile name")
    out_path = profiles_dir / f"{safe_name}.json"
    doc = {
        "schema": "friction-wheel-profile/1",
        "name": safe_name,
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "notes": notes,
        "wheels": {str(k): wheels_data[k] for k in sorted(wheels_data)},
    }
    tmp = out_path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(doc, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    tmp.replace(out_path)
    return out_path


def list_profiles(profiles_dir: Path = PROFILES_DIR) -> list[dict]:
    if not profiles_dir.exists():
        return []
    entries = []
    for path in sorted(profiles_dir.glob("*.json")):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            entries.append({"file": path, "data": data})
        except Exception:
            continue
    return entries


_CONFIG_BLOCK_RE = re.compile(
    r"(#define\s+FRICTION_MOTOR_CONFIGS\s*\{\s*\\\s*\n)(.*?)(\n\s*\})",
    re.DOTALL,
)
_MOTOR_ENTRY_RE = re.compile(
    r"\{\s*\.can_bus\s*=\s*(\d+)\s*,\s*\.id\s*=\s*(\d+)\s*,\s*\.direction\s*=\s*(-?\d+)\s*,"
    r"\s*\.kp\s*=\s*([-+0-9.eE]+f?)\s*,\s*\.ki\s*=\s*([-+0-9.eE]+f?)\s*,\s*"
    r"\.current_limit\s*=\s*([-+0-9.eE]+f?)\s*\}"
)


def parse_friction_config_h(path: Path = FRICTION_CONFIG_H) -> dict[int, dict]:
    text = path.read_text(encoding="utf-8")
    m = _CONFIG_BLOCK_RE.search(text)
    if not m:
        raise ValueError(f"FRICTION_MOTOR_CONFIGS macro not found in {path}")
    body = m.group(2)
    entries = list(_MOTOR_ENTRY_RE.finditer(body))
    if len(entries) != 3:
        raise ValueError(f"Expected 3 motor entries in FRICTION_MOTOR_CONFIGS, found {len(entries)}")
    parsed: dict[int, dict] = {}
    for idx, em in enumerate(entries, start=1):
        parsed[idx] = {
            "can_bus": int(em.group(1)),
            "id": int(em.group(2)),
            "direction": int(em.group(3)),
            "kp": float(em.group(4).rstrip("f")),
            "ki": float(em.group(5).rstrip("f")),
            "kd": 0.0,
            "current_limit": float(em.group(6).rstrip("f")),
        }
    return parsed


def update_friction_config_h(path: Path, wheel_updates: dict[int, dict]) -> dict[int, dict]:
    """Update only specified wheels in FRICTION_MOTOR_CONFIGS, preserving others."""
    text = path.read_text(encoding="utf-8")
    m = _CONFIG_BLOCK_RE.search(text)
    if not m:
        raise ValueError(f"FRICTION_MOTOR_CONFIGS macro not found in {path}")
    current = parse_friction_config_h(path)
    merged: dict[int, dict] = {}
    for w in (1, 2, 3):
        entry = dict(current[w])
        if w in wheel_updates:
            upd = wheel_updates[w]
            if "direction" in upd:
                entry["direction"] = int(upd["direction"])
            if "kp" in upd:
                entry["kp"] = float(upd["kp"])
            if "ki" in upd:
                entry["ki"] = float(upd["ki"])
            if "current_limit" in upd:
                entry["current_limit"] = float(upd["current_limit"])
        merged[w] = entry

    lines = []
    for w in (1, 2, 3):
        e = merged[w]
        comma = "," if w < 3 else " "
        lines.append(
            f"    {{.can_bus = {e['can_bus']}, .id = {e['id']}, .direction = {e['direction']}, "
            f".kp = {e['kp']:.2f}f, .ki = {e['ki']:.2f}f, .current_limit = {e['current_limit']:.1f}f}}{comma} \\"
        )
    new_text = text[:m.start()] + m.group(1) + "\n".join(lines) + m.group(3) + text[m.end():]
    tmp = path.with_suffix(".h.tmp")
    tmp.write_text(new_text, encoding="utf-8")
    tmp.replace(path)
    return merged


class BoardClient:
    """Safe board command/telemetry controller for friction_bench."""

    def __init__(self, transport: ConsoleTransport) -> None:
        self.tx = transport
        self.latest_flog1: dict | None = None
        self.latest_flog2: dict | None = None
        self.pitch_angles: list[dict] = []
        self.pitch_ctrls: list[dict] = []
        self.param_snapshot: dict | None = None
        self.ramp_rpm_s: float = 2000.0
        self.base_limits: dict[int, float] = {1: 14000.0, 2: 14000.0, 3: 14000.0}
        self._authority_acquired = False
        self._pitch_was_active = False

    def drain(self, duration_s: float) -> list[str]:
        collected: list[str] = []
        end = time.monotonic() + duration_s
        while time.monotonic() < end:
            wait = min(0.02, max(0.001, end - time.monotonic()))
            lines = self.tx.poll_lines(wait)
            for ln in lines:
                f1 = parse_flog1(ln)
                if f1 is not None:
                    self.latest_flog1 = f1
                    continue
                f2 = parse_flog2(ln)
                if f2 is not None:
                    self.latest_flog2 = f2
                    continue
                pc = parse_pitch_ctrl([ln])
                if pc is not None:
                    self.pitch_ctrls.append(pc)
            collected.extend(lines)
        return collected

    def read_param_snapshot(self) -> dict:
        for _attempt in range(2):
            self.tx.send("param read\r\n")
            dl = time.monotonic() + 1.2
            lines: list[str] = []
            while time.monotonic() < dl:
                lines.extend(self.drain(0.06))
                if any(PARAM_END_RE.match(l) for l in lines):
                    snap = parse_param_snapshot(lines)
                    if snap is not None:
                        self.param_snapshot = snap
                        return snap
        raise RuntimeError("Failed to read valid CRC32 parameter snapshot via `param read`")

    def read_flog(self, timeout_s: float = 0.8) -> tuple[dict, dict]:
        prev_seq = self.latest_flog1["seq"] if self.latest_flog1 else -1
        self.latest_flog1 = None
        self.latest_flog2 = None
        self.tx.send("flog\r\n")
        dl = time.monotonic() + timeout_s
        while time.monotonic() < dl:
            self.drain(0.03)
            if self.latest_flog1 is not None and self.latest_flog2 is not None:
                if self.latest_flog1["seq"] == self.latest_flog2["seq"] and self.latest_flog1["seq"] != prev_seq:
                    return self.latest_flog1, self.latest_flog2
        if self.latest_flog1 is not None and self.latest_flog2 is not None:
            return self.latest_flog1, self.latest_flog2
        raise RuntimeError("Timeout waiting for FLOG1/FLOG2 reply")

    def read_status_detail(self) -> dict:
        self.tx.send("status detail\r\n")
        dl = time.monotonic() + 1.8
        lines: list[str] = []
        while time.monotonic() < dl:
            chunk = self.drain(0.06)
            lines.extend(chunk)
            if any(l.startswith("--------------------------") for l in chunk):
                break
        return parse_status_detail(lines)

    def acquire_control(self, need_mask: int, max_temp: int = 60) -> dict:
        self.tx.send("stream off\r\n")
        self.drain(0.30)

        self.tx.send("pitch status\r\n")
        pitch_pre = parse_pitch_ctrl(self.drain(0.45))
        self._pitch_was_active = pitch_pre is not None and pitch_pre["state"] == "ACTIVE"

        self.tx.send("source usb\r\n")
        src_lines = self.drain(0.30)
        if not any("source=USB" in l or "FRSOURCE," in l for l in src_lines):
            raise RuntimeError("Failed to acquire `source usb` console ownership")
        self._authority_acquired = True

        self.tx.send("off\r\nfeed off\r\n")
        self.drain(0.25)

        self.tx.send("pitch status\r\n")
        pitch_post = parse_pitch_ctrl(self.drain(0.45))
        if (
            pitch_pre is not None and pitch_pre["state"] == "ACTIVE"
            and pitch_post is not None and pitch_post["state"] != "ACTIVE"
        ):
            raise RuntimeError(f"Pitch disarmed on source usb ({pitch_pre['state']} -> {pitch_post['state']})")

        snap = self.read_param_snapshot()
        vals = snap["values"]
        self.ramp_rpm_s = max(500.0, vals[0])
        for w in (1, 2, 3):
            self.base_limits[w] = vals[4 + 4 * (w - 1)]

        f1, f2 = self.read_flog()
        if (f1["online_mask"] & need_mask) != need_mask:
            raise RuntimeError(
                f"Pre-flight failed: online_mask=0x{f1['online_mask']:x}, needed=0x{need_mask:x}. "
                "Check 24V power and CAN1 cables."
            )
        detail = self.read_status_detail()
        for w in (1, 2, 3):
            if (need_mask & (1 << (w - 1))) and detail["temps"].get(w, 0) >= max_temp:
                raise RuntimeError(f"Pre-flight failed: F{w} temperature {detail['temps'][w]}C >= {max_temp}C")
        return {"flog1": f1, "flog2": f2, "param": snap, "detail": detail}

    def apply_wheel_pid(self, wheel: int, kp: float, ki: float, kd: float, limit: float) -> None:
        if not (KP_HARD_MIN <= kp <= KP_HARD_MAX):
            raise ValueError(f"Kp={kp} out of hard bounds [{KP_HARD_MIN}, {KP_HARD_MAX}]")
        if not (KI_HARD_MIN <= ki <= KI_HARD_MAX):
            raise ValueError(f"Ki={ki} out of hard bounds [{KI_HARD_MIN}, {KI_HARD_MAX}]")
        if not (CURRENT_HARD_MIN <= limit <= CURRENT_HARD_MAX):
            raise ValueError(f"current_limit={limit} out of hard bounds [{CURRENT_HARD_MIN}, {CURRENT_HARD_MAX}]")

        self.tx.send("off\r\n")
        self.drain(0.10)
        self.tx.send(f"pid {wheel} {kp:.3f} {ki:.3f} {kd:.4f} {limit:.0f}\r\n")
        dl = time.monotonic() + 0.8
        queued = False
        while time.monotonic() < dl:
            lines = self.drain(0.03)
            if any(FRCMD_QUEUED_RE.match(l) for l in lines):
                queued = True
                break
        if not queued:
            raise RuntimeError(f"Did not receive FRCMD QUEUED ack for pid F{wheel}")

        self.drain(0.05)
        snap = self.read_param_snapshot()
        base_idx = 1 + 4 * (wheel - 1)
        rb_kp, rb_ki, rb_kd, rb_lim = snap["values"][base_idx:base_idx + 4]
        if (
            abs(rb_kp - kp) > 0.01
            or abs(rb_ki - ki) > 0.01
            or abs(rb_kd - kd) > 0.005
            or abs(rb_lim - round(limit)) > 2.0
        ):
            raise RuntimeError(
                f"PID readback mismatch on F{wheel}: wrote ({kp},{ki},{kd},{limit}) "
                f"got ({rb_kp:.3f},{rb_ki:.3f},{rb_kd:.4f},{rb_lim:.1f})"
            )

    def wait_coast(self, wheel: int, min_wait_s: float = 0.7, max_wait_s: float = 3.0) -> None:
        self.wait_wheels_below([wheel], below_rpm=400, min_wait_s=min_wait_s, max_wait_s=max_wait_s)

    def wait_wheels_below(
        self,
        wheels: list[int],
        below_rpm: int = 1500,
        min_wait_s: float = 0.6,
        max_wait_s: float = 12.0,
    ) -> None:
        self.tx.send("off\r\n")
        t0 = time.monotonic()
        self.drain(min_wait_s)
        while time.monotonic() - t0 < max_wait_s:
            f1, _ = self.read_flog()
            if all(abs(f1["rpm"][w - 1]) < below_rpm for w in wheels):
                return
            time.sleep(0.20)

    def run_rpm_segment(
        self,
        mask: int,
        target_rpms: list[int],
        duration_s: float,
        max_temp: int = 60,
        poll_period_s: float = FLOG_POLL_PERIOD_S,
        check_overspeed: bool = True,
    ) -> list[dict]:
        """Run a controlled speed segment with keepalive and 1-kHz flog sampling."""
        for idx, r in enumerate(target_rpms):
            if (mask & (1 << idx)) and abs(r) > RPM_HARD_MAX:
                raise ValueError(f"Target RPM {r} exceeds RPM_HARD_MAX={RPM_HARD_MAX}")

        self.latest_flog1 = None
        self.latest_flog2 = None
        self.tx.send("flog reset\r\n")
        self.drain(0.03)
        set_cmd = f"set {mask} {target_rpms[0]} {target_rpms[1]} {target_rpms[2]}\r\n"

        windows: list[dict] = []
        last_seq = 0
        t0 = time.monotonic()
        next_keepalive = t0
        next_flog = t0 + poll_period_s
        stall_since: list[float | None] = [None, None, None]

        while time.monotonic() - t0 < duration_s:
            now = time.monotonic()
            if now >= next_keepalive:
                self.tx.send(set_cmd)
                next_keepalive = now + KEEPALIVE_PERIOD_S
            if now >= next_flog:
                self.tx.send("flog\r\n")
                next_flog = now + poll_period_s

            self.drain(0.02)
            f1 = self.latest_flog1
            f2 = self.latest_flog2
            if f1 is not None and f1["seq"] > last_seq:
                last_seq = f1["seq"]
                windows.append(f1)
                if f1["fault"] != 0 or (f1["online_mask"] & mask) != mask:
                    raise RuntimeError(f"Safety fault during run: FLOG1={f1}")
                for idx in range(3):
                    if not (mask & (1 << idx)):
                        continue
                    if target_rpms[idx] > 0 and f1["min_rpm"][idx] < -200:
                        self.tx.send("off\r\n")
                        raise RuntimeError(
                            f"F{idx + 1} DIRECTION REVERSED (min_rpm={f1['min_rpm'][idx]}): "
                            "swap two motor phase wires or flip `.direction = -1` in friction_config.h."
                        )
                    if check_overspeed and f1["max_rpm"][idx] > abs(target_rpms[idx]) + 650:
                        raise RuntimeError(f"Overspeed abort F{idx + 1}: max={f1['max_rpm'][idx]} RPM")
                    if abs(f1["rpm"][idx]) < 100 and f1["iqpk"][idx] >= 6000:
                        if stall_since[idx] is None:
                            stall_since[idx] = now
                        elif now - stall_since[idx] >= 0.45:  # type: ignore[operator]
                            raise RuntimeError(f"Stall abort on F{idx + 1}: rpm={f1['rpm'][idx]} iqpk={f1['iqpk'][idx]}")
                    else:
                        stall_since[idx] = None
            if self._pitch_was_active and f2 is not None and (f2["p_fault"] != 0):
                raise RuntimeError(f"Pitch fault abort during run: p_fault={f2['p_fault']}")

        # Collect one final tail window (must NOT run slow status detail while active!)
        self.tx.send(set_cmd)
        self.tx.send("flog\r\n")
        self.drain(0.08)
        if self.latest_flog1 is not None and self.latest_flog1["seq"] > last_seq:
            windows.append(self.latest_flog1)
        return windows

    def release_control(self) -> None:
        cmds = ("off\r\n", "feed off\r\n", "log 1\r\n", "source remote\r\n", "stream on\r\n")
        if not self._authority_acquired:
            cmds = ("stream on\r\n",)
        for cmd in cmds:
            try:
                self.tx.send(cmd)
                time.sleep(0.05)
            except Exception:
                break
        try:
            self.drain(0.25)
        except Exception:
            pass


class WheelTuner:
    """4-stage swap tuning orchestrator: direction -> model ID -> Kp/Ki tune -> multi-wheel verify."""

    def __init__(self, client: BoardClient, max_temp: int = 60) -> None:
        self.client = client
        self.max_temp = max_temp

    def _mask_rpms(self, wheel: int, rpm: int) -> tuple[int, list[int]]:
        rpms = [0, 0, 0]
        rpms[wheel - 1] = rpm
        return 1 << (wheel - 1), rpms

    def check_temps(self, wheels: list[int]) -> dict[int, int]:
        if self.max_temp >= 100:
            return {}
        self.client.tx.send("off\r\n")
        self.client.drain(0.10)
        detail = self.client.read_status_detail()
        for w in wheels:
            if detail["temps"].get(w, 0) >= self.max_temp:
                raise RuntimeError(f"Overtemp abort F{w}: {detail['temps'][w]}C >= {self.max_temp}C")
        return detail["temps"]

    def stage1_direction_check(self, wheel: int, current_limit: float) -> dict:
        limit = min(6000.0, current_limit)
        self.client.apply_wheel_pid(wheel, 1.5, 0.15, 0.0, limit)
        self.client.tx.send("off\r\n")
        self.client.drain(0.10)
        mask, rpms = self._mask_rpms(wheel, 600)
        windows = self.client.run_rpm_segment(mask, rpms, 0.70, max_temp=self.max_temp, check_overspeed=False)
        self.client.tx.send("off\r\n")
        self.client.drain(0.35)

        if not windows:
            raise RuntimeError(f"F{wheel} direction check produced no flog windows")
        last = windows[-1]
        end_rpm = last["rpm"][wheel - 1]
        min_rpm = min(w["min_rpm"][wheel - 1] for w in windows)
        if end_rpm < -150 or min_rpm < -200:
            raise RuntimeError(
                f"F{wheel} DIRECTION REVERSED (end_rpm={end_rpm}, min_rpm={min_rpm}): "
                "swap two motor phase wires or flip `.direction = -1` in friction_config.h."
            )
        if end_rpm < 250:
            raise RuntimeError(f"F{wheel} failed to spin up to 600 RPM (end_rpm={end_rpm})")
        return {"end_rpm": end_rpm, "iqpk": max(w["iqpk"][wheel - 1] for w in windows)}

    def stage2_identify(self, wheel: int, current_limit: float) -> tuple[dict, float, float]:
        self.client.apply_wheel_pid(wheel, 1.8, 0.20, 0.0, min(current_limit, 10000.0))
        self.client.wait_coast(wheel, min_wait_s=0.4, max_wait_s=1.8)
        self.client.tx.send("off\r\n")
        self.client.drain(0.10)

        mask, rpms_low = self._mask_rpms(wheel, 2000)
        _, rpms_high = self._mask_rpms(wheel, 4500)
        low_s = max(1.2, 2000.0 / self.client.ramp_rpm_s + 0.5)
        ramp_s = max(1.5, 2500.0 / self.client.ramp_rpm_s + 0.6)

        w_low = self.client.run_rpm_segment(mask, rpms_low, low_s, max_temp=self.max_temp)
        w_ramp = self.client.run_rpm_segment(mask, rpms_high, ramp_s, max_temp=self.max_temp)

        # Coast down with off while sampling flog
        self.client.tx.send("off\r\n")
        self.client.latest_flog1 = None
        self.client.latest_flog2 = None
        self.client.tx.send("flog reset\r\n")
        self.client.drain(0.05)
        w_coast: list[dict] = []
        last_seq = 0
        t0 = time.monotonic()
        while time.monotonic() - t0 < 0.85:
            self.client.tx.send("flog\r\n")
            self.client.drain(0.14)
            f1 = self.client.latest_flog1
            if f1 is not None and f1["seq"] > last_seq:
                last_seq = f1["seq"]
                w_coast.append(f1)

        ss_low_iq = statistics.median([w["iqpk"][wheel - 1] for w in w_low[-2:]]) if len(w_low) >= 2 else None
        ss_high_iq = statistics.median([w["iqpk"][wheel - 1] for w in w_ramp[-2:]]) if len(w_ramp) >= 2 else None
        self.check_temps([wheel])
        model = estimate_wheel_model(w_ramp, ss_low_iq, ss_high_iq, w_coast, wheel - 1)
        kp0, ki0 = compute_baseline_pid(model["alpha_rpm_s_per_raw"])
        return model, kp0, ki0

    def _run_trial(self, wheel: int, kp: float, ki: float, limit: float, target_rpm: int, hold_s: float) -> dict:
        self.client.wait_coast(wheel, min_wait_s=0.6, max_wait_s=2.5)
        self.client.apply_wheel_pid(wheel, kp, ki, 0.0, limit)
        self.client.tx.send("off\r\n")
        self.client.drain(0.10)

        ramp_s = target_rpm / self.client.ramp_rpm_s
        run_s = max(hold_s, ramp_s + 1.15)
        mask, rpms = self._mask_rpms(wheel, target_rpm)
        try:
            windows = self.client.run_rpm_segment(mask, rpms, run_s, max_temp=self.max_temp)
            self.client.tx.send("off\r\n")
            self.client.drain(0.10)
            res = score_flog_trial(windows, wheel - 1, float(target_rpm), tail_count=4)
            self.check_temps([wheel])
        except RuntimeError as exc:
            self.client.tx.send("off\r\n")
            self.client.drain(0.15)
            if "Overtemp" in str(exc):
                raise
            res = {"ok": False, "reason": str(exc), "score": 1e9}
        res["kp"] = kp
        res["ki"] = ki
        res["target_rpm"] = target_rpm
        return res

    def stage3_tune_wheel(
        self,
        wheel: int,
        kp0: float,
        ki0: float,
        limit: float,
        tune_rpm: int = 3500,
        verify_rpm: int = 5000,
        hold_s: float = 2.6,
    ) -> dict:
        trials: list[dict] = []
        seen: set[tuple[float, float]] = set()

        # 3a: Kp sweep around physics-derived baseline
        kp_candidates = []
        for factor in (0.65, 0.90, 1.20, 1.55):
            k = round(clamp(kp0 * factor, KP_SEARCH_MIN, KP_SEARCH_MAX), 2)
            if k not in kp_candidates:
                kp_candidates.append(k)

        for kp in kp_candidates:
            ki = round(clamp(kp * 0.12, KI_SEARCH_MIN, KI_SEARCH_MAX), 2)
            seen.add((kp, ki))
            print(f"    [3a Kp] F{wheel} Kp={kp:.2f} Ki={ki:.2f} @ {tune_rpm} RPM ...", end=" ", flush=True)
            res = self._run_trial(wheel, kp, ki, limit, tune_rpm, hold_s)
            trials.append(res)
            self._print_trial(res)

        ok_3a = sorted([r for r in trials if r["ok"]], key=lambda r: r["score"])
        kp_best = ok_3a[0]["kp"] if ok_3a else round(clamp(kp0, KP_SEARCH_MIN, KP_SEARCH_MAX), 2)

        # 3b: Ki sweep at kp_best
        for ratio in (0.08, 0.15, 0.24):
            ki = round(clamp(kp_best * ratio, KI_SEARCH_MIN, KI_SEARCH_MAX), 2)
            if (kp_best, ki) in seen:
                continue
            seen.add((kp_best, ki))
            print(f"    [3b Ki] F{wheel} Kp={kp_best:.2f} Ki={ki:.2f} @ {tune_rpm} RPM ...", end=" ", flush=True)
            res = self._run_trial(wheel, kp_best, ki, limit, tune_rpm, hold_s)
            trials.append(res)
            self._print_trial(res)

        ok_all = sorted([r for r in trials if r["ok"]], key=lambda r: r["score"])
        if not ok_all:
            raise RuntimeError(f"All tuning candidates rejected on F{wheel}: {trials}")
        best = ok_all[0]
        kp_best, ki_best = best["kp"], best["ki"]

        # 3c: High-speed verification at verify_rpm
        print(f"    [3c Verify] F{wheel} Kp={kp_best:.2f} Ki={ki_best:.2f} @ {verify_rpm} RPM ...", end=" ", flush=True)
        v1 = self._run_trial(wheel, kp_best, ki_best, limit, verify_rpm, max(hold_s, verify_rpm / self.client.ramp_rpm_s + 0.9))
        self._print_trial(v1)
        chosen_verify = v1

        needs_damped = (
            not v1["ok"]
            or v1["tail_pk2pk"] > 120.0
            or v1["overshoot"] > 150.0
            or v1["tail_iqpk_max"] > 2200
        )
        if needs_damped:
            kp_d = round(clamp(kp_best * 0.80, KP_SEARCH_MIN, KP_SEARCH_MAX), 2)
            ki_d = round(clamp(ki_best * 0.80, KI_SEARCH_MIN, KI_SEARCH_MAX), 2)
            if (kp_d, ki_d) != (kp_best, ki_best):
                print(f"    [3c Damped] F{wheel} Kp={kp_d:.2f} Ki={ki_d:.2f} @ {verify_rpm} RPM ...", end=" ", flush=True)
                v2 = self._run_trial(wheel, kp_d, ki_d, limit, verify_rpm, max(hold_s, verify_rpm / self.client.ramp_rpm_s + 0.9))
                self._print_trial(v2)
                if v2["ok"] and (not v1["ok"] or v2["score"] < v1["score"]):
                    kp_best, ki_best = kp_d, ki_d
                    chosen_verify = v2

        if not chosen_verify["ok"]:
            raise RuntimeError(f"F{wheel} failed high-RPM verification at {verify_rpm} RPM: {chosen_verify}")

        return {
            "kp": kp_best,
            "ki": ki_best,
            "kd": 0.0,
            "current_limit": limit,
            "tune_best": best,
            "verify": chosen_verify,
            "trials": trials,
        }

    @staticmethod
    def _print_trial(res: dict) -> None:
        if res["ok"]:
            print(
                f"score={res['score']:.3f} pk2pk={res['tail_pk2pk']:.0f} "
                f"bias={res['tail_bias']:+.0f} over={res['overshoot']:.0f} "
                f"iqpk={res['tail_iqpk_max']} settle={res['settle_s']:.2f}s",
                flush=True,
            )
        else:
            print(f"REJECT({res['reason']})", flush=True)

    def stage4_multi_wheel_verify(self, wheels: list[int], configs: dict[int, dict], rpms_to_check: tuple[int, ...] = (3000, 5000)) -> dict:
        mask = sum(1 << (w - 1) for w in wheels)
        for w in wheels:
            c = configs[w]
            self.client.apply_wheel_pid(w, c["kp"], c["ki"], c.get("kd", 0.0), c["current_limit"])
        first_rpm = rpms_to_check[0] if rpms_to_check else 3000
        self.client.wait_wheels_below(wheels, below_rpm=max(800, first_rpm - 800), min_wait_s=0.6, max_wait_s=15.0)
        self.client.tx.send("off\r\n")
        self.client.drain(0.15)

        report: dict[str, dict] = {}
        for rpm in rpms_to_check:
            vec = [rpm if w in wheels else 0 for w in (1, 2, 3)]
            run_s = max(2.4, rpm / self.client.ramp_rpm_s + 1.25)
            windows = self.client.run_rpm_segment(mask, vec, run_s, max_temp=self.max_temp)
            tail = windows[-3:] if len(windows) >= 3 else windows
            per_wheel = {}
            means = []
            for w in wheels:
                mean_r = statistics.mean(x["rpm"][w - 1] for x in tail)
                pk2pk = max(x["max_rpm"][w - 1] for x in tail) - min(x["min_rpm"][w - 1] for x in tail)
                iqpk = max(x["iqpk"][w - 1] for x in tail)
                means.append(mean_r)
                per_wheel[str(w)] = {
                    "mean_rpm": round(mean_r, 1),
                    "tail_pk2pk": round(pk2pk, 1),
                    "iqpk": int(iqpk),
                }
            spread = round(max(means) - min(means), 1) if len(means) > 1 else 0.0
            ready_ok = all((x["ready_mask"] & mask) == mask for x in tail)
            report[str(rpm)] = {"per_wheel": per_wheel, "spread_rpm": spread, "all_ready": ready_ok}
        self.check_temps(wheels)
        return report


def parse_wheels_arg(text: str) -> list[int]:
    wheels = [int(x.strip()) for x in text.split(",") if x.strip()]
    if not wheels or any(w not in (1, 2, 3) for w in wheels) or len(set(wheels)) != len(wheels):
        raise argparse.ArgumentTypeError("wheels must be unique subset of 1,2,3 (e.g. 1,2 or 1,2,3)")
    return sorted(wheels)


def open_transport(args: argparse.Namespace, log_path: Path) -> ConsoleTransport:
    if getattr(args, "port", None):
        return SerialTransport(args.port, log_path=log_path)
    return BluetoothTransport(args.mac, args.channel, log_path=log_path)


def run_flash() -> None:
    print("[FLASH] Building firmware with `make -f Makefile.friction -j8` ...", flush=True)
    subprocess.run(["make", "-f", "Makefile.friction", "-j8"], cwd=REPO_ROOT, check=True)
    hex_path = REPO_ROOT / "build" / "friction_bench" / "Meta-Embedded-NG-friction_bench.hex"
    print(f"[FLASH] Flashing {hex_path} via flash-powerdebugger ...", flush=True)
    subprocess.run(["flash-tools", "flash-powerdebugger", str(hex_path)], cwd=REPO_ROOT, check=True)


def cmd_check(args: argparse.Namespace) -> int:
    LOGS_DIR.mkdir(parents=True, exist_ok=True)
    log_path = LOGS_DIR / f"wheel_check_{datetime.now().strftime('%Y%m%d_%H%M%S')}.log"
    need_mask = sum(1 << (w - 1) for w in args.wheels)
    tx = open_transport(args, log_path)
    client = BoardClient(tx)
    try:
        info = client.acquire_control(need_mask, max_temp=args.max_temp)
        f1 = info["flog1"]
        vals = info["param"]["values"]
        print(f"[CHECK] Online mask=0x{f1['online_mask']:x} CAN={info['detail']['can']} temps={info['detail']['temps']}")
        for w in args.wheels:
            i = 1 + 4 * (w - 1)
            print(f"  F{w} RAM PID: kp={vals[i]:.3f} ki={vals[i + 1]:.3f} kd={vals[i + 2]:.4f} limit={vals[i + 3]:.0f}")
        if args.spin_check:
            tuner = WheelTuner(client, max_temp=args.max_temp)
            try:
                for w in args.wheels:
                    res = tuner.stage1_direction_check(w, min(args.current_limit, client.base_limits[w]))
                    print(f"  F{w} 600 RPM dir OK: end_rpm={res['end_rpm']}, iqpk={res['iqpk']}")
            finally:
                for w in args.wheels:
                    i = 1 + 4 * (w - 1)
                    client.apply_wheel_pid(w, vals[i], vals[i + 1], vals[i + 2], vals[i + 3])
        return 0
    finally:
        client.release_control()
        tx.close()


def cmd_tune(args: argparse.Namespace) -> int:
    LOGS_DIR.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = LOGS_DIR / f"wheel_tune_{stamp}.log"
    need_mask = sum(1 << (w - 1) for w in args.wheels)
    profile_name = args.profile or f"custom_{stamp}"

    tx = open_transport(args, log_path)
    client = BoardClient(tx)
    try:
        print(f"[TUNE] Connecting for wheels={args.wheels}, profile={profile_name}, log={log_path}", flush=True)
        info = client.acquire_control(need_mask, max_temp=args.max_temp)
        vals = info["param"]["values"]

        # Start from current config.h if available, else RAM snapshot
        existing_cfg = parse_friction_config_h(FRICTION_CONFIG_H) if FRICTION_CONFIG_H.exists() else {}
        tuned_wheels: dict[int, dict] = {}
        for w in (1, 2, 3):
            idx = 1 + 4 * (w - 1)
            tuned_wheels[w] = existing_cfg.get(w, {
                "can_bus": 1, "id": w, "direction": 1,
                "kp": round(vals[idx], 3), "ki": round(vals[idx + 1], 3), "kd": 0.0,
                "current_limit": round(vals[idx + 3], 1),
            })

        tuner = WheelTuner(client, max_temp=args.max_temp)
        for w in args.wheels:
            compile_ceiling = existing_cfg[w]["current_limit"] if w in existing_cfg else client.base_limits[w]
            limit = min(args.current_limit, compile_ceiling)
            print(f"\n=== F{w} 标定开始 (current_limit={limit:.0f}) ===", flush=True)
            if not args.skip_dir_check:
                d_res = tuner.stage1_direction_check(w, limit)
                print(f"  [Stage 1] 方向正常: 600 RPM -> end_rpm={d_res['end_rpm']}", flush=True)

            if args.skip_id:
                kp0 = round(clamp(vals[1 + 4 * (w - 1)], KP_SEARCH_MIN, KP_SEARCH_MAX), 2)
                ki0 = round(clamp(vals[2 + 4 * (w - 1)], KI_SEARCH_MIN, KI_SEARCH_MAX), 2)
                model = {"quality": "skipped"}
            else:
                model, kp0, ki0 = tuner.stage2_identify(w, limit)
                print(f"  [Stage 2] 模型辨识 ({model['quality']}): alpha={model['alpha_rpm_s_per_raw']} -> 基准 Kp0={kp0:.2f}, Ki0={ki0:.2f}", flush=True)

            t_res = tuner.stage3_tune_wheel(w, kp0, ki0, limit, args.tune_rpm, args.verify_rpm, args.hold_s)
            tuned_wheels[w] = {
                "can_bus": tuned_wheels[w]["can_bus"],
                "id": tuned_wheels[w]["id"],
                "direction": tuned_wheels[w]["direction"],
                "kp": t_res["kp"],
                "ki": t_res["ki"],
                "kd": 0.0,
                "current_limit": limit,
                "model": model,
                "verify": t_res["verify"],
            }
            print(f"  [F{w} 完成] Kp={t_res['kp']:.2f}, Ki={t_res['ki']:.2f}, verify_score={t_res['verify']['score']:.3f}", flush=True)

        print(f"\n=== Stage 4: 多轮联动一致性复测 wheels={args.wheels} ===", flush=True)
        multi = tuner.stage4_multi_wheel_verify(args.wheels, tuned_wheels)
        for rpm_str, rep in multi.items():
            print(f"  @{rpm_str} RPM: spread={rep['spread_rpm']} RPM, all_ready={rep['all_ready']}, detail={rep['per_wheel']}", flush=True)

        saved_path = save_profile(profile_name, tuned_wheels, notes=f"Tuned wheels {args.wheels}; multi={multi}")
        print(f"\n[PROFILE] 已保存档案: {saved_path}", flush=True)

        if args.write_config:
            updates = {w: tuned_wheels[w] for w in args.wheels}
            update_friction_config_h(FRICTION_CONFIG_H, updates)
            print(f"[CONFIG] 已写回 {FRICTION_CONFIG_H}（仅更新 wheels={args.wheels}）", flush=True)
            if args.flash:
                client.release_control()
                tx.close()
                run_flash()
                return 0
        return 0
    finally:
        client.release_control()
        tx.close()


def cmd_profiles(args: argparse.Namespace) -> int:
    if args.action == "list":
        entries = list_profiles()
        if not entries:
            print("No profiles found in", PROFILES_DIR)
            return 0
        for e in entries:
            d = e["data"]
            w_summary = " | ".join(
                f"F{k}:({v['kp']:.2f},{v['ki']:.2f},{v['current_limit']:.0f})"
                for k, v in sorted(d["wheels"].items())
            )
            print(f"{d['name']}  [{d.get('created_at', '?')}]  {w_summary}")
        return 0

    if args.action == "show":
        if not args.name:
            raise SystemExit("profiles show requires a profile name")
        print(json.dumps(load_profile(args.name), indent=2, ensure_ascii=False))
        return 0

    if args.action == "save-current":
        if not args.name:
            raise SystemExit("profiles save-current requires a profile name")
        cfg = parse_friction_config_h(FRICTION_CONFIG_H)
        out = save_profile(args.name, cfg, notes="Saved from friction_config.h")
        print(f"Saved {out}")
        return 0

    return 1


def cmd_apply(args: argparse.Namespace) -> int:
    prof = load_profile(args.profile)
    target_wheels = args.wheels if args.wheels else [1, 2, 3]
    updates = {w: prof["wheels"][str(w)] for w in target_wheels if str(w) in prof["wheels"]}
    if not updates:
        raise SystemExit(f"Profile {args.profile} has no matching wheels {target_wheels}")

    if args.to_board:
        LOGS_DIR.mkdir(parents=True, exist_ok=True)
        log_path = LOGS_DIR / f"wheel_apply_{datetime.now().strftime('%Y%m%d_%H%M%S')}.log"
        tx = open_transport(args, log_path)
        client = BoardClient(tx)
        try:
            need_mask = sum(1 << (w - 1) for w in updates)
            client.acquire_control(need_mask)
            for w, c in sorted(updates.items()):
                client.apply_wheel_pid(w, float(c["kp"]), float(c["ki"]), float(c.get("kd", 0.0)), float(c["current_limit"]))
                print(f"[APPLY_RAM] F{w} -> kp={c['kp']} ki={c['ki']} limit={c['current_limit']} (CRC verified)")
        finally:
            client.release_control()
            tx.close()

    if args.write_config:
        update_friction_config_h(FRICTION_CONFIG_H, updates)
        print(f"[APPLY_CFG] Updated {FRICTION_CONFIG_H} for wheels {sorted(updates)}")
        if args.flash:
            run_flash()
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)

    def add_conn_args(p: argparse.ArgumentParser) -> None:
        p.add_argument("--mac", default=DEFAULT_BT_MAC, help=f"Bluetooth MAC (default {DEFAULT_BT_MAC})")
        p.add_argument("--channel", type=int, default=DEFAULT_BT_CHANNEL, help="RFCOMM channel (default 1)")
        p.add_argument("--port", default=None, help="Optional USB CDC serial port (e.g. /dev/ttyACM0)")

    p_chk = sub.add_parser("check", help="Verify wheel online/temp/CAN state and optional 600 RPM dir check")
    add_conn_args(p_chk)
    p_chk.add_argument("--wheels", type=parse_wheels_arg, default=[1, 2, 3])
    p_chk.add_argument("--spin-check", action="store_true", help="Also run 600 RPM direction spin check")
    p_chk.add_argument("--current-limit", type=float, default=14000.0)
    p_chk.add_argument("--max-temp", type=int, default=60)

    p_tune = sub.add_parser("tune", help="Run 4-stage ID + Kp/Ki tuning + multi-wheel verification")
    add_conn_args(p_tune)
    p_tune.add_argument("--wheels", type=parse_wheels_arg, default=[1, 2, 3])
    p_tune.add_argument("--profile", default=None, help="Profile name to save")
    p_tune.add_argument("--current-limit", type=float, default=14000.0)
    p_tune.add_argument("--tune-rpm", type=int, default=3500)
    p_tune.add_argument("--verify-rpm", type=int, default=5000)
    p_tune.add_argument("--hold-s", type=float, default=2.6)
    p_tune.add_argument("--max-temp", type=int, default=60)
    p_tune.add_argument("--skip-dir-check", action="store_true")
    p_tune.add_argument("--skip-id", action="store_true")
    p_tune.add_argument("--write-config", action="store_true", help="Update FRICTION_MOTOR_CONFIGS in friction_config.h")
    p_tune.add_argument("--flash", action="store_true", help="Build and flash after --write-config")

    p_prof = sub.add_parser("profiles", help="List, inspect, or snapshot saved wheel PID profiles")
    p_prof.add_argument("action", choices=["list", "show", "save-current"])
    p_prof.add_argument("name", nargs="?", default=None)

    p_apply = sub.add_parser("apply", help="Apply a saved profile to RAM, friction_config.h, or flash")
    add_conn_args(p_apply)
    p_apply.add_argument("--profile", required=True)
    p_apply.add_argument("--wheels", type=parse_wheels_arg, default=None)
    p_apply.add_argument("--to-board", action="store_true")
    p_apply.add_argument("--write-config", action="store_true")
    p_apply.add_argument("--flash", action="store_true")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.cmd == "check":
        return cmd_check(args)
    if args.cmd == "tune":
        return cmd_tune(args)
    if args.cmd == "profiles":
        return cmd_profiles(args)
    if args.cmd == "apply":
        return cmd_apply(args)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
