#!/usr/bin/env python3
"""Automated 5-shot live firing test at 5000 RPM over JDY-31-SPP Bluetooth.

Leaves Pitch untouched, acquires USB console authority cleanly via
`source usb -> off`, clears feeder interlock via `feed off`, waits for
5000 RPM READY + steady baseline using compact 1-kHz `flog` windows,
fires 5 single shots spaced 5.0 s apart, captures 1-kHz bite windows for
every shot via `flog` and freezes 1-kHz `scope` across shot #5, restores
DT7 `source remote`, and prints quantitative metrics across all 5 motors.
"""

from __future__ import annotations

import argparse
import re
import select
import socket
import time
from datetime import datetime
from pathlib import Path

MAC = "20:26:41:ED:CC:57"
CHANNEL = 1
DEFAULT_RPM = 5000
DEFAULT_SHOTS = 5
DEFAULT_INTERVAL_S = 5.00
DEFAULT_READY_WAIT_S = 5.00
SCOPE_FREEZE_DELAY_S = 0.22
KEEPALIVE_PERIOD_S = 0.10
FLOG_SPINUP_PERIOD_S = 0.25
FLOG_BITE_DELAY_S = 0.85
FLOG_IDLE_PERIOD_S = 0.80
READY_WAIT_POLL_S = 0.25

FEEDER_STATE_NAMES = {
    0: "DISABLED",
    1: "READY",
    2: "ADVANCE",
    3: "REVERSE",
    4: "SETTLE",
    5: "FAULT",
}

FEEDER_STATE_RE = re.compile(
    r"^FEEDER_STATE,(\w+),fault=(\d+),indexes=(\d+),rejected=(\d+),"
    r"effort_milli=(-?\d+),target_mrad=(-?\d+),enabled=(\d+)"
)
FEEDER_PERM_RE = re.compile(
    r"^FEEDER_PERM,permitted=(\d+),grant=(\d+),reasons=(\d+),needs_off=(\d+)"
)
PITCH_ANGLE_RE = re.compile(
    r"^PITCH_ANGLE,raw_mrad=(-?\d+),raw_deg=[^,]+,joint_mrad=(-?\d+),joint_deg=([^,]+),rate_mrad_s=(-?\d+)"
)
PITCH_CTRL_RE = re.compile(
    r"^PITCH_CTRL,state=(\w+),en=(\d+),usb_mode=(\d+),target_mrad=(-?\d+),torque_mNm=(-?\d+),grav_mNm=(-?\d+),fault=0x([0-9a-fA-F]+),"
)
SCOPE_INFO_RE = re.compile(
    r"^\[scope\].*first=(\d+)\s+next=(\d+)\s+frozen=(\d+)"
)
FSCOPE_W_RE = re.compile(
    r"^\[fscope_w\]\s+seq=(\d+)\s+wheel=(\d+)\s+rx=(\d+)\s+target=(-?\d+)\s+ref=(-?\d+)\s+"
    r"rpm=(-?\d+)\s+out=(-?\d+)\s+p=(-?\d+)\s+i=(-?\d+)\s+d=(-?\d+)\s+iq=(-?\d+)\s+temp=(\d+)\s+flags=(\d+)"
)
SHOT_META_RE = re.compile(
    r"^SHOT_META,total=(\d+),stored=(\d+),unexpected=(\d+),last_unexp_ms=(-?\d+)"
)


class BtSession:
    def __init__(self) -> None:
        self.sock: socket.socket | None = None
        self.rx_buf = bytearray()
        self.raw_file = None

    def connect(self, log_path: Path) -> None:
        self.raw_file = log_path.open("w", encoding="utf-8")
        last_exc: Exception | None = None
        for attempt in range(3):
            if attempt > 0:
                time.sleep(3.5)
            s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
            s.settimeout(12.0)
            try:
                s.connect((MAC, CHANNEL))
                s.settimeout(2.0)
                self.sock = s
                self.rx_buf.clear()
                return
            except OSError as exc:
                last_exc = exc
                try:
                    s.close()
                except OSError:
                    pass
                print(f"[AUTO] BT connect retry {attempt + 1}/3 ({exc})", flush=True)
        assert last_exc is not None
        raise last_exc

    def send(self, text: str) -> None:
        if self.sock is None:
            raise OSError("socket closed")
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

    def drain(self, duration_s: float) -> list[str]:
        all_lines: list[str] = []
        end = time.monotonic() + duration_s
        while time.monotonic() < end:
            all_lines.extend(self.poll_lines(0.02))
        return all_lines

    def close(self) -> None:
        if self.sock is not None:
            for cmd in ("off\r\n", "feed off\r\n", "log 1\r\n", "source remote\r\n", "stream on\r\n"):
                try:
                    self.send(cmd)
                    time.sleep(0.05)
                except OSError:
                    break
            try:
                self.drain(0.3)
            except OSError:
                pass
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
        if self.raw_file is not None:
            self.raw_file.close()
            self.raw_file = None


def parse_telemetry_lines(lines: list[str], state: dict) -> None:
    for line in lines:
        p = line.split(",")
        tag = p[0]
        if tag == "FLOG1" and len(p) >= 28:
            try:
                flog1 = {
                    "seq": int(p[1]),
                    "ms": int(p[2]),
                    "samples": int(p[3]),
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
                state["latest_flog1"] = flog1
                state["flog1_by_seq"][flog1["seq"]] = flog1
                state["flog_updated"] = True
            except ValueError:
                pass
        elif tag == "FLOG2" and len(p) >= 20:
            try:
                flog2 = {
                    "seq": int(p[1]),
                    "f_state": int(p[2]),
                    "f_fault": int(p[3]),
                    "indexes": int(p[4]),
                    "f_eff_pk_milli": int(p[5]),
                    "f_rate_pk_mrad_s": int(p[6]),
                    "f_ang_mrad": int(p[7]),
                    "f_temp_c": int(p[8]),
                    "p_state": int(p[12]),
                    "p_fault": int(p[13]),
                    "p_tgt_mrad": int(p[14]),
                    "p_ang_mrad": int(p[15]),
                    "p_span_mrad": int(p[16]),
                    "p_err_pk_mrad": int(p[17]),
                    "p_trq_pk_mNm": int(p[18]),
                    "p_temp_c": int(p[19]),
                }
                state["latest_flog2"] = flog2
                state["flog2_by_seq"][flog2["seq"]] = flog2
                state["flog_updated"] = True
            except ValueError:
                pass
        elif tag == "FS" and len(p) >= 21:
            try:
                fs = {
                    "seq": int(p[1]),
                    "sample_ms": int(p[3]),
                    "fault": int(p[9]),
                    "active_fault": int(p[10]),
                    "req_mask": int(p[11]),
                    "en_mask": int(p[12]),
                    "online_mask": int(p[13]),
                    "ready_mask": int(p[14]),
                    "all_ready": int(p[15]),
                    "phase": int(p[16]),
                }
                state["fs_history"].append(fs)
                state["latest_fs"] = fs
            except ValueError:
                pass
        elif tag == "FW" and len(p) >= 21:
            try:
                w = int(p[2])
                if w in (1, 2, 3):
                    fw = {
                        "seq": int(p[1]),
                        "wheel": w,
                        "rpm": int(p[9]) / 1000.0,
                        "temp": int(p[6]),
                        "iq": int(p[13]),
                        "sat": int(p[18]),
                    }
                    state["latest_fw"][w] = fw
                    state["fw_history"][w].append(fw)
            except ValueError:
                pass
        elif tag == "SHOT" and len(p) >= 20:
            try:
                ev = {
                    "seq": int(p[1]),
                    "tx": int(p[2]),
                    "cmd_ms": int(p[3]),
                    "t_start": int(p[4]),
                    "t_done": int(p[5]),
                    "bite_cnt": int(p[6]),
                    "t_bite": int(p[7]),
                    "dt_done_bite": int(p[8]),
                    "park_mrad": int(p[9]),
                    "park_mod": int(p[10]),
                    "step_mrad": int(p[11]),
                    "over_mrad": int(p[12]),
                    "eff_m": int(p[13]),
                    "retries": int(p[14]),
                    "drop_rpm": int(p[15]),
                    "iq_pk": int(p[16]),
                    "end_st": int(p[17]),
                    "f_flt": int(p[18]),
                    "fr_flt": int(p[19]),
                    "bite_mod": int(p[20]) if len(p) >= 21 else -1,
                    "bite2_dt": int(p[21]) if len(p) >= 22 else -1,
                }
                state["shot_events"][ev["seq"]] = ev
            except ValueError:
                pass
        else:
            m = SHOT_META_RE.match(line)
            if m:
                state["shot_meta"] = {
                    "total": int(m.group(1)),
                    "stored": int(m.group(2)),
                    "unexpected": int(m.group(3)),
                    "last_unexp_ms": int(m.group(4)),
                }
                continue
            m = FEEDER_STATE_RE.match(line)
            if m:
                state["feeder"] = {
                    "state": m.group(1),
                    "fault": int(m.group(2)),
                    "indexes": int(m.group(3)),
                    "rejected": int(m.group(4)),
                    "effort_milli": int(m.group(5)),
                }
                continue
            m = FEEDER_PERM_RE.match(line)
            if m:
                state["feeder_needs_off"] = int(m.group(4))
                continue
            m = PITCH_ANGLE_RE.match(line)
            if m:
                state["pitch_angles"].append({
                    "joint_mrad": int(m.group(2)),
                    "joint_deg": m.group(3),
                    "rate_mrad_s": int(m.group(4)),
                })
                continue
            m = PITCH_CTRL_RE.match(line)
            if m:
                state["pitch_ctrls"].append({
                    "state": m.group(1),
                    "target_mrad": int(m.group(4)),
                    "torque_mNm": int(m.group(5)),
                    "fault_hex": m.group(7),
                })


def check_flog_safety(
    state: dict,
    now: float,
    stall_since: float | None,
    phase: str,
    check_feeder_fault: bool = False,
) -> float | None:
    f1 = state["latest_flog1"]
    f2 = state["latest_flog2"]
    if f1 is not None:
        if f1["fault"] != 0 or f1["online_mask"] != 7:
            raise RuntimeError(f"Friction safety abort during {phase}: FLOG1={f1}")
        if f1["en_mask"] == 7:
            stalled = [
                (i + 1, f1["rpm"][i], f1["iqpk"][i])
                for i in range(3)
                if abs(f1["rpm"][i]) < 100 and abs(f1["iqpk"][i]) >= 6000
            ]
            if stalled:
                if stall_since is None:
                    stall_since = now
                elif now - stall_since >= 0.50:
                    raise RuntimeError(f"Stall abort >=0.50s during {phase} (possible jammed ball): {stalled}")
            else:
                stall_since = None
        else:
            stall_since = None

    if f2 is not None:
        if f2["f_temp_c"] >= 70:
            raise RuntimeError(f"Feeder overtemp abort during {phase}: {f2['f_temp_c']}C")
        if f2["p_temp_c"] >= 70:
            raise RuntimeError(f"Pitch overtemp abort during {phase}: {f2['p_temp_c']}C")
        if state.get("pitch_was_active", False) and f2["p_fault"] != 0:
            raise RuntimeError(f"Pitch fault abort during {phase}: p_fault={f2['p_fault']} p_state={f2['p_state']}")
        if check_feeder_fault and (f2["f_state"] == 5 or f2["f_fault"] != 0):
            sname = FEEDER_STATE_NAMES.get(f2["f_state"], str(f2["f_state"]))
            raise RuntimeError(
                f"Feeder FAULT during {phase}: state={sname} f_fault={f2['f_fault']} "
                f"indexes={f2['indexes']} ang_mrad={f2['f_ang_mrad']}"
            )
    return stall_since


def keepalive_wait(bt: BtSession, state: dict, duration_s: float, next_keepalive: float, set_cmd: str) -> float:
    end = time.monotonic() + duration_s
    while True:
        now = time.monotonic()
        if now >= end:
            return next_keepalive
        if now >= next_keepalive:
            bt.send(set_cmd)
            next_keepalive = now + KEEPALIVE_PERIOD_S
        wait = min(0.02, max(0.001, end - now))
        parse_telemetry_lines(bt.poll_lines(wait), state)


def _pick_bite_record(
    current: tuple[dict, dict] | None,
    cur1: dict | None,
    cur2: dict | None,
) -> tuple[dict, dict] | None:
    """Capture the initial bite window and replace it if a delayed retry hits a deeper wheel drop."""
    if cur1 is None or cur2 is None or cur1["seq"] != cur2["seq"]:
        return current
    if current is None:
        return (cur1, cur2) if cur1["seq"] == 1 else current
    if min(cur1["min_rpm"]) < min(current[0]["min_rpm"]) - 150:
        return (cur1, cur2)
    return current


def _is_ready_for_next_shot(f1: dict | None, f2: dict | None, target_rpm: int) -> bool:
    """True only when all 3 wheels are stable at target speed and feeder returned to READY."""
    if f1 is None or f2 is None:
        return False
    return (
        f1["online_mask"] == 7
        and f1["en_mask"] == 7
        and f1["fault"] == 0
        and f1["ready_mask"] == 7
        and min(f1["rpm"]) >= target_rpm - 200
        and f2["f_state"] == 1
        and f2["f_fault"] == 0
    )


def _should_extra_wait(f1: dict | None, f2: dict | None, target_rpm: int) -> bool:
    """Wait past --interval if feeder is still indexing/retrying cleanly or wheels are still recovering."""
    if f1 is None or f2 is None:
        return True
    if f2["f_fault"] != 0 or f2["f_state"] == 5 or f1["fault"] != 0 or f1["online_mask"] != 7:
        return False
    return (
        f2["f_state"] in (2, 3, 4)
        or f1["ready_mask"] != 7
        or min(f1["rpm"]) < target_rpm - 200
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Automated friction+feeder live firing test over Bluetooth")
    parser.add_argument("--shots", type=int, default=DEFAULT_SHOTS, help="Number of single shots to fire")
    parser.add_argument("--interval", type=float, default=DEFAULT_INTERVAL_S, help="Seconds between shot triggers")
    parser.add_argument(
        "--ready-wait",
        type=float,
        default=DEFAULT_READY_WAIT_S,
        help="Max extra seconds to wait for feeder/wheels READY after --interval",
    )
    parser.add_argument("--rpm", type=int, default=DEFAULT_RPM, help="Target friction wheel RPM")
    parser.add_argument(
        "--scope-delay",
        type=float,
        default=SCOPE_FREEZE_DELAY_S,
        help="Seconds after final shot trigger before freezing 1-kHz scope",
    )
    return parser.parse_args()


def _print_shot_event_summary(shot_records: list[dict], state: dict, target_rpm: int) -> None:
    events = [state["shot_events"][k] for k in sorted(state.get("shot_events", {}))]
    meta = state.get("shot_meta")
    if not events and meta is None:
        return
    print("\n--- 1kHz 逐发事件核对 (SHOT) ---")
    if meta is not None:
        print(
            f"SHOT_META: total={meta['total']} stored={meta['stored']} "
            f"unexpected={meta['unexpected']} last_unexp_ms={meta['last_unexp_ms']}"
        )
    if not events:
        return
    print("seq | tx  | t_start  | t_done   | bite | t_bite   | dt_done_bite | park_mod | bmod | b2_dt | step | over | eff_m | ret | drop | iq_pk")
    dts: list[int] = []
    pos_dts: list[int] = []
    single_cnt = 0
    double_cnt = 0
    dry_cnt = 0
    for ev in events:
        if ev["dt_done_bite"] != -9999:
            dts.append(ev["dt_done_bite"])
            if ev["dt_done_bite"] > 0:
                pos_dts.append(ev["dt_done_bite"])
        if ev["bite_cnt"] == 0:
            dry_cnt += 1
        elif ev["bite_cnt"] == 1:
            single_cnt += 1
        else:
            double_cnt += 1
        print(
            f"{ev['seq']:3d} | {ev['tx']:3d} | {ev['t_start']:8d} | {ev['t_done']:8d} | "
            f"{ev['bite_cnt']:4d} | {ev['t_bite']:8d} | {ev['dt_done_bite']:12d} | "
            f"{ev['park_mod']:8d} | {ev.get('bite_mod', -1):4d} | {ev.get('bite2_dt', -1):5d} | "
            f"{ev['step_mrad']:4d} | {ev['over_mrad']:4d} | "
            f"{ev['eff_m']:5d} | {ev['retries']:3d} | {ev['drop_rpm']:4d} | {ev['iq_pk']:5d}"
        )
    supp_cnt = max(0, len(events) - len(shot_records)) if shot_records else 0
    print(
        f"单/双/空发统计: single={single_cnt}, double={double_cnt}, dry={dry_cnt}"
        + (f", 补拨记录={supp_cnt}" if supp_cnt > 0 else "")
    )
    if dts:
        max_pos = max(pos_dts) if pos_dts else 0
        print(f"dt_done_bite 范围: min={min(dts)} ms, max={max(dts)} ms (最大正延迟=+{max_pos} ms)")
    if len(events) == len(shot_records):
        mismatches = []
        for idx, (rec, ev) in enumerate(zip(shot_records, events), 1):
            flog_drop = target_rpm - min(rec["flog1"]["min_rpm"])
            flog_bite = flog_drop >= 250 and max(rec["flog1"]["iqpk"]) >= 4000
            shot_bite = ev["bite_cnt"] > 0
            if flog_bite != shot_bite:
                mismatches.append((idx, flog_bite, flog_drop, ev["bite_cnt"]))
        if mismatches:
            print(f"一致性核对: 发现 {len(mismatches)} 处不一致 -> {mismatches}")
        else:
            print(f"一致性核对: 100% 一致 ({len(events)}/{len(events)} 发与 FLOG1 掉速判定完全吻合)")


def main() -> int:
    args = parse_args()
    shot_count = max(1, args.shots)
    shot_interval_s = max(0.8, args.interval)
    ready_wait_s = max(0.0, args.ready_wait)
    target_rpm = max(1000, min(7000, args.rpm))
    scope_delay_s = max(0.05, args.scope_delay)

    logs_dir = Path(__file__).resolve().parents[2] / "logs"
    logs_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    raw_log = logs_dir / f"auto_fire_{target_rpm}_{stamp}.log"
    scope_log = logs_dir / f"auto_fire_scope_{stamp}.log"

    state: dict = {
        "latest_flog1": None,
        "latest_flog2": None,
        "flog1_by_seq": {},
        "flog2_by_seq": {},
        "flog_updated": False,
        "fs_history": [],
        "latest_fs": None,
        "latest_fw": {},
        "fw_history": {1: [], 2: [], 3: []},
        "feeder": None,
        "feeder_needs_off": 1,
        "pitch_angles": [],
        "pitch_ctrls": [],
        "shot_events": {},
        "shot_meta": None,
    }

    bt = BtSession()
    aborted_reason: str | None = None
    shot_records: list[dict] = []
    spin_cmd_t: float | None = None
    ready_t: float | None = None
    start_idx: int | None = None
    end_idx: int | None = None

    try:
        bt.connect(raw_log)
        print(f"[AUTO] Connected {MAC} | log={raw_log}", flush=True)

        bt.send("stream off\r\n")
        parse_telemetry_lines(bt.drain(0.45), state)

        bt.send("pitch status\r\n")
        parse_telemetry_lines(bt.drain(0.55), state)
        pitch_pre = state["pitch_ctrls"][-1] if state["pitch_ctrls"] else None
        state["pitch_was_active"] = pitch_pre is not None and pitch_pre["state"] == "ACTIVE"

        bt.send("source usb\r\n")
        parse_telemetry_lines(bt.drain(0.35), state)

        bt.send("off\r\n")
        parse_telemetry_lines(bt.drain(0.35), state)

        for _attempt in range(2):
            bt.send("feed off\r\n")
            parse_telemetry_lines(bt.drain(0.25), state)
            bt.send("feed status\r\n")
            parse_telemetry_lines(bt.drain(0.55), state)
            if state["feeder"] and state["feeder"]["state"] == "READY" and state["feeder_needs_off"] == 0:
                break

        bt.send("pitch status\r\n")
        parse_telemetry_lines(bt.drain(0.55), state)
        pitch_post = state["pitch_ctrls"][-1] if state["pitch_ctrls"] else None

        print(
            f"[AUTO] Pre-check feeder={state['feeder']} needs_off={state['feeder_needs_off']} "
            f"pitch={state['pitch_angles'][-1] if state['pitch_angles'] else None} "
            f"pitch_ctrl_pre={pitch_pre} pitch_ctrl_post={pitch_post}",
            flush=True,
        )
        if (
            pitch_pre is not None and pitch_pre["state"] == "ACTIVE"
            and pitch_post is not None and pitch_post["state"] != "ACTIVE"
        ):
            raise RuntimeError(
                f"Pitch disarmed on source usb ({pitch_pre['state']} -> {pitch_post['state']})"
            )
        if not state["feeder"] or state["feeder"]["state"] != "READY" or state["feeder_needs_off"] != 0:
            raise RuntimeError(
                f"Feeder not READY before spinup: {state['feeder']} needs_off={state['feeder_needs_off']}"
            )
        start_idx = state["feeder"]["indexes"]

        bt.send("stream off\r\nflog reset\r\nflog shots reset\r\n")
        parse_telemetry_lines(bt.drain(0.30), state)

        t0 = time.monotonic()
        spin_cmd_t = t0
        next_keepalive = t0
        next_flog = t0 + FLOG_SPINUP_PERIOD_S
        set_cmd = f"set 7 {target_rpm} {target_rpm} {target_rpm}\r\n"

        # Wait for ready_mask == 7 and en_mask == 7 held for 1.5s steady baseline
        steady_since: float | None = None
        stall_since: float | None = None
        while True:
            now = time.monotonic()
            if now >= next_keepalive:
                bt.send(set_cmd)
                next_keepalive = now + KEEPALIVE_PERIOD_S
            if now >= next_flog:
                bt.send("flog\r\n")
                next_flog = now + FLOG_SPINUP_PERIOD_S
            parse_telemetry_lines(bt.poll_lines(0.02), state)
            stall_since = check_flog_safety(state, now, stall_since, "spinup", check_feeder_fault=True)
            f1 = state["latest_flog1"]
            if f1 is not None and state["flog_updated"]:
                state["flog_updated"] = False
                if f1["en_mask"] == 7 and f1["ready_mask"] == 7:
                    if ready_t is None:
                        ready_t = now
                        steady_since = now
                        print(f"[AUTO] READY at +{ready_t - spin_cmd_t:.2f}s (ms={f1['ms']} rpm={f1['rpm']})", flush=True)
                    elif now - steady_since >= 1.5:
                        break
                else:
                    steady_since = None
            elif f1 is not None and steady_since is not None:
                if f1["en_mask"] == 7 and f1["ready_mask"] == 7 and now - steady_since >= 1.5:
                    break
            if now - spin_cmd_t > 8.0:
                raise RuntimeError(f"Timeout waiting for {target_rpm} RPM READY: latest_flog1={state['latest_flog1']}")

        # Fire shots spaced shot_interval_s apart (allowing extra bounded wait if feeder is still finishing/retrying)
        for shot_num in range(1, shot_count + 1):
            f1 = state["latest_flog1"]
            f2 = state["latest_flog2"]
            if not _is_ready_for_next_shot(f1, f2, target_rpm):
                raise RuntimeError(f"Unsafe before shot {shot_num}: FLOG1={f1} FLOG2={f2}")

            pre_rpms = list(f1["rpm"])
            state["latest_flog1"] = None
            state["latest_flog2"] = None
            bt.send("flog reset\r\n")
            next_keepalive = keepalive_wait(bt, state, 0.06, next_keepalive, set_cmd)

            t_shot = time.monotonic()
            bt.send("feed single\r\n")
            print(f"[AUTO] Shot #{shot_num}/{shot_count} triggered at t={t_shot - t0:.2f}s | pre_rpms={pre_rpms}", flush=True)

            freeze_done = shot_num != shot_count
            next_freeze_try = t_shot + scope_delay_s
            freeze_tries = 0
            bite_flog_sent = False
            bite_record: tuple[dict, dict] | None = None
            next_idle_flog = t_shot + FLOG_BITE_DELAY_S + FLOG_IDLE_PERIOD_S

            while time.monotonic() - t_shot < shot_interval_s:
                now = time.monotonic()
                if now >= next_keepalive:
                    bt.send(set_cmd)
                    next_keepalive = now + KEEPALIVE_PERIOD_S
                if not freeze_done and now >= next_freeze_try and freeze_tries < 6:
                    bt.send("scope freeze\r\n")
                    freeze_tries += 1
                    next_freeze_try = now + 0.12
                if not bite_flog_sent and now - t_shot >= FLOG_BITE_DELAY_S:
                    bt.send("flog\r\n")
                    bite_flog_sent = True
                elif bite_flog_sent and now >= next_idle_flog:
                    bt.send("flog\r\n")
                    next_idle_flog = now + FLOG_IDLE_PERIOD_S

                lines_now = bt.poll_lines(0.02)
                for ln in lines_now:
                    if "[scope_freeze] accepted=1" in ln:
                        freeze_done = True
                        print(f"[AUTO] scope freeze accepted (+{now - t_shot:.3f}s after shot #{shot_num})", flush=True)
                parse_telemetry_lines(lines_now, state)
                stall_since = check_flog_safety(state, now, stall_since, f"shot {shot_num}", check_feeder_fault=True)

                if bite_flog_sent:
                    bite_record = _pick_bite_record(bite_record, state["latest_flog1"], state["latest_flog2"])

            if bite_record is None and state["latest_flog1"] and state["latest_flog2"]:
                bite_record = (state["latest_flog1"], state["latest_flog2"])

            f1_end = state["latest_flog1"]
            f2_end = state["latest_flog2"]
            extra_wait_s = 0.0
            if ready_wait_s > 0.0 and _should_extra_wait(f1_end, f2_end, target_rpm):
                wait_start = time.monotonic()
                wait_deadline = wait_start + ready_wait_s
                wait_prev_seq = f1_end["seq"] if f1_end is not None else -1
                wait_prev_ms = f1_end["ms"] if f1_end is not None else -1
                print(
                    f"[AUTO] Shot #{shot_num} waiting for READY "
                    f"(f_state={f2_end['f_state'] if f2_end else None}, "
                    f"ready_mask={f1_end['ready_mask'] if f1_end else None})",
                    flush=True,
                )
                bt.send("flog\r\n")
                next_wait_flog = wait_start + READY_WAIT_POLL_S
                while time.monotonic() < wait_deadline:
                    now = time.monotonic()
                    if now >= next_keepalive:
                        bt.send(set_cmd)
                        next_keepalive = now + KEEPALIVE_PERIOD_S
                    if now >= next_wait_flog:
                        bt.send("flog\r\n")
                        next_wait_flog = now + READY_WAIT_POLL_S
                    lines_now = bt.poll_lines(0.02)
                    parse_telemetry_lines(lines_now, state)
                    stall_since = check_flog_safety(
                        state, now, stall_since, f"shot {shot_num} wait", check_feeder_fault=True
                    )
                    cur1 = state["latest_flog1"]
                    cur2 = state["latest_flog2"]
                    bite_record = _pick_bite_record(bite_record, cur1, cur2)
                    if (
                        cur1 is not None
                        and cur2 is not None
                        and cur1["seq"] == cur2["seq"]
                        and (cur1["seq"] != wait_prev_seq or cur1["ms"] != wait_prev_ms)
                    ):
                        wait_prev_seq = cur1["seq"]
                        wait_prev_ms = cur1["ms"]
                        if _is_ready_for_next_shot(cur1, cur2, target_rpm):
                            extra_wait_s = now - wait_start
                            print(
                                f"[AUTO] Shot #{shot_num} ready after +{extra_wait_s:.2f}s extra wait "
                                f"(idx={cur2['indexes']})",
                                flush=True,
                            )
                            break
                        if not _should_extra_wait(cur1, cur2, target_rpm):
                            extra_wait_s = now - wait_start
                            break
                else:
                    extra_wait_s = time.monotonic() - wait_start
                f1_end = state["latest_flog1"]
                f2_end = state["latest_flog2"]

            end_idx = f2_end["indexes"] if f2_end else end_idx
            if f2_end and (f2_end["f_state"] == 5 or f2_end["f_fault"] != 0):
                raise RuntimeError(f"Feeder FAULT after shot {shot_num}: FLOG2={f2_end}")

            if bite_record is not None:
                b1, b2 = bite_record
                post_rpms = list(f1_end["rpm"]) if f1_end is not None else list(b1["rpm"])
                shot_records.append({
                    "shot": shot_num,
                    "t_s": t_shot - t0,
                    "flog1": b1,
                    "flog2": b2,
                    "post_rpms": post_rpms,
                    "extra_wait_s": extra_wait_s,
                })
                drops = [target_rpm - x for x in b1["min_rpm"]]
                wait_note = f" extra_wait={extra_wait_s:.2f}s" if extra_wait_s > 0.0 else ""
                print(
                    f"[AUTO] Shot #{shot_num} bite | min_rpm={b1['min_rpm']} drops={drops} "
                    f"iqpk={b1['iqpk']} sat_ms={b1['sat_ms']} post={post_rpms} | "
                    f"idx={b2['indexes']} f_eff={b2['f_eff_pk_milli']}m p_span={b2['p_span_mrad']}mrad{wait_note}",
                    flush=True,
                )

        # Ensure final flog snapshot and Pitch post-check
        bt.send("flog\r\npitch status\r\n")
        next_keepalive = keepalive_wait(bt, state, 0.55, next_keepalive, set_cmd)
        if state["latest_flog2"] is not None:
            end_idx = state["latest_flog2"]["indexes"]

        # Safe stop friction/feeder and restore log 1, then fetch final SHOT ring buffer
        bt.send("off\r\nfeed off\r\nstream off\r\nlog 1\r\n")
        parse_telemetry_lines(bt.drain(0.8), state)
        bt.send("flog shots\r\n")
        parse_telemetry_lines(bt.drain(1.2), state)

        # Query scope info and export 1-kHz captured window across Shot #5
        bt.send("scope\r\n")
        scope_info_lines = bt.drain(0.6)
        first_seq = next_seq = frozen = 0
        for line in scope_info_lines:
            m = SCOPE_INFO_RE.match(line)
            if m:
                first_seq, next_seq, frozen = int(m.group(1)), int(m.group(2)), int(m.group(3))
                print(f"[AUTO] Scope info: first={first_seq} next={next_seq} frozen={frozen}", flush=True)

        if frozen == 1 and next_seq > first_seq:
            start_seq = first_seq
            fscope_rows: dict[tuple[int, int], dict[str, float | int]] = {}
            with scope_log.open("w", encoding="utf-8") as sf:
                for seq in range(start_seq, next_seq, 2):
                    bt.send(f"scope {seq}\r\n")
                    deadline = time.monotonic() + 1.5
                    got_end = False
                    while time.monotonic() < deadline:
                        lines = bt.poll_lines(0.02)
                        for ln in lines:
                            sf.write(ln + "\n")
                            m = FSCOPE_W_RE.match(ln)
                            if m:
                                w_seq, w_idx = int(m.group(1)), int(m.group(2))
                                fscope_rows[(w_seq, w_idx)] = {
                                    "seq": w_seq,
                                    "wheel": w_idx,
                                    "target": int(m.group(4)) / 1000.0,
                                    "rpm": int(m.group(6)) / 1000.0,
                                    "out": int(m.group(7)),
                                    "iq": int(m.group(11)),
                                    "temp": int(m.group(12)),
                                    "flags": int(m.group(13)),
                                }
                            if ln.startswith("[scope_end]"):
                                got_end = True
                                break
                        if got_end:
                            break
                    time.sleep(0.04)
            state["fscope_rows"] = fscope_rows
            print(f"[AUTO] Scope exported {len(fscope_rows)} wheel-samples -> {scope_log}", flush=True)

    except Exception as exc:
        aborted_reason = f"{type(exc).__name__}: {exc}"
        print(f"[AUTO_ABORT] {aborted_reason}", flush=True)
    finally:
        bt.close()

    # Quantitative report
    print(f"\n================ {target_rpm} RPM 全自动 {shot_count} 发汇总报告 ================")
    print(f"原始日志: {raw_log}")
    if scope_log.exists():
        print(f"1kHz Scope: {scope_log}")
    if aborted_reason:
        print(f"异常中断: {aborted_reason}")
    if spin_cmd_t is not None and ready_t is not None:
        print(f"起转至 READY 耗时: {(ready_t - spin_cmd_t) * 1000:.0f} ms")
    print(f"拨盘索引计数: {start_idx} -> {end_idx} (期望 +{shot_count})")

    if shot_records:
        print("\n--- 每发 1kHz 窗口极值表 (flog) ---")
        print("Shot | t(s)  | wait  | F1_min(drop) | F2_min(drop) | F3_min(drop) | iqpk(F1/F2/F3) | sat_ms | feed_eff | feed_rate | idx | post_rpm | p_span | p_err | p_trq")
        for rec in shot_records:
            b1, b2 = rec["flog1"], rec["flog2"]
            d = [target_rpm - x for x in b1["min_rpm"]]
            w_s = float(rec.get("extra_wait_s", 0.0))
            w_str = f"+{w_s:4.2f}" if w_s > 0.0 else "  -  "
            print(
                f"#{rec['shot']:<3} | {rec['t_s']:5.2f} | {w_str} | "
                f"{b1['min_rpm'][0]:4d}({d[0]:4d})   | "
                f"{b1['min_rpm'][1]:4d}({d[1]:4d})   | "
                f"{b1['min_rpm'][2]:4d}({d[2]:4d})   | "
                f"{b1['iqpk'][0]:5d}/{b1['iqpk'][1]:5d}/{b1['iqpk'][2]:5d} | "
                f"{b1['sat_ms'][0]:2d}/{b1['sat_ms'][1]:2d}/{b1['sat_ms'][2]:2d} | "
                f"{b2['f_eff_pk_milli']:8d} | {b2['f_rate_pk_mrad_s']:9d} | {b2['indexes']:3d} | "
                f"{rec['post_rpms']} | "
                f"{b2['p_span_mrad']:6d} | {b2['p_err_pk_mrad']:5d} | {b2['p_trq_pk_mNm']:5d}"
            )

    fscope = state.get("fscope_rows")
    if fscope:
        print(f"\n--- 第 {shot_count} 发 1kHz Scope 精确咬弹波形分析 ---")
        for w in (1, 2, 3):
            series = sorted([v for (_seq, wh), v in fscope.items() if wh == w], key=lambda x: x["seq"])
            if not series:
                continue
            min_pt = min(series, key=lambda x: x["rpm"])
            max_iq = max(abs(int(x["iq"])) for x in series)
            sat_ms = sum(1 for x in series if (int(x["flags"]) & 8) != 0)
            drop = target_rpm - float(min_pt["rpm"])
            rec_ms = None
            for pt in series:
                if int(pt["seq"]) > int(min_pt["seq"]) and float(pt["rpm"]) >= target_rpm - 100.0:
                    rec_ms = int(pt["seq"]) - int(min_pt["seq"])
                    break
            print(
                f"F{w}: min={float(min_pt['rpm']):.1f} RPM (掉速={drop:.1f} RPM at seq={min_pt['seq']}), "
                f"峰值电流={max_iq}, 饱和={sat_ms} ms, 恢复至±100RPM耗时={rec_ms} ms"
            )

    _print_shot_event_summary(shot_records, state, target_rpm)

    if state["pitch_angles"]:
        angs = [p["joint_mrad"] for p in state["pitch_angles"]]
        print(f"\nPitch 静止跟踪: min={min(angs)} mrad, max={max(angs)} mrad, end={angs[-1]} mrad ({state['pitch_angles'][-1]['joint_deg']} deg)")
    return 0 if not aborted_reason else 1


if __name__ == "__main__":
    raise SystemExit(main())
