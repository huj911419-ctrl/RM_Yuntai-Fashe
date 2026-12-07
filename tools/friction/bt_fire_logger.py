#!/usr/bin/env python3
"""Live Bluetooth firing telemetry recorder and analyzer (flog + legacy dual-mode).

Automatically detects whether the flashed firmware supports the compact 1-kHz-window
`flog` command (`FLOG1`+`FLOG2` at 8 Hz). If running an earlier build without `flog`,
falls back seamlessly to `log period 350` + `log 2` + `feed status` + `pitch status`,
saving both the raw console log (`fire_raw_<ts>.log`) and unified CSV rows
(`fire_session_<ts>.csv`), while printing real-time shot/dip/fault events.
"""

from __future__ import annotations

import argparse
import csv
import re
import shutil
import signal
import socket
import statistics
import sys
import time
from datetime import datetime
from pathlib import Path

DEFAULT_MAC = "20:26:41:ED:CC:57"
DEFAULT_CHANNEL = 1
FEEDER_TORQUE_LIMIT_NM = 2.4

FLOG1_FIELDS = [
    "seq", "now_ms", "win_samples", "rc_online", "s1", "s2", "gear", "tgt_rpm",
    "online_mask", "enabled_mask", "ready_mask", "fric_fault",
    "rpm1", "rpm2", "rpm3", "min1", "min2", "min3", "max1", "max2", "max3",
    "iqpk1", "iqpk2", "iqpk3", "sat1", "sat2", "sat3",
]

FLOG2_FIELDS = [
    "seq", "f_state", "f_fault", "indexes", "f_eff_pk_milli", "f_rate_pk_mrad_s",
    "f_ang_mrad", "f_temp_C", "jog_act", "jog_rev", "jog_jam",
    "p_state", "p_fault", "p_tgt_mrad", "p_ang_mrad", "p_span_mrad",
    "p_err_pk_mrad", "p_trq_pk_mNm", "p_temp_C",
]

CSV_FIELDS = ["host_ts"] + FLOG1_FIELDS + FLOG2_FIELDS[1:]

FEEDER_STATE_NAMES = {
    "DISABLED": 0, "READY": 1, "ADVANCE": 2, "REVERSE": 3, "SETTLE": 4, "FAULT": 5,
}
PITCH_STATE_NAMES = {
    "DISARMED": 0, "STARTING": 1, "ACTIVE": 2, "FAULT": 3,
}

FEEDER_STATE_RE = re.compile(
    r"^FEEDER_STATE,(\w+),fault=(\d+),indexes=(\d+),rejected=(\d+),"
    r"effort_milli=(-?\d+),target_mrad=(-?\d+),enabled=(\d+)"
)
FEEDER_DRIVE_RE = re.compile(
    r"^FEEDER_DRIVE,state=(\d+),fault=(\d+),available=(\d+),fb=(\d+),"
    r"mode=(\d+),ref=(\d+),angle_mrad=(-?\d+),rate_mrad_s=(-?\d+),temp_c=(-?\d+)"
)
FEEDER_JOG_RE = re.compile(
    r"^FEEDER_JOG,active=(\d+),rev=(\d+),jam=(\d+),retries=(\d+),"
    r"effort_milli=(-?\d+),target_mrad_s=(-?\d+)"
)
PITCH_ANGLE_RE = re.compile(
    r"^PITCH_ANGLE,raw_mrad=(-?\d+),raw_deg=[^,]+,joint_mrad=(-?\d+),joint_deg=[^,]+,rate_mrad_s=(-?\d+)"
)
PITCH_CTRL_RE = re.compile(
    r"^PITCH_CTRL,state=(\w+),en=(\d+),usb_mode=(\d+),target_mrad=(-?\d+),"
    r"torque_mNm=(-?\d+),grav_mNm=(-?\d+),fault=0x([0-9a-fA-F]+),"
)


def parse_flog1(line: str) -> dict[str, int] | None:
    if not line.startswith("FLOG1,"):
        return None
    parts = line.split(",")[1:]
    if len(parts) != len(FLOG1_FIELDS):
        return None
    try:
        return {k: int(v) for k, v in zip(FLOG1_FIELDS, parts)}
    except ValueError:
        return None


def parse_flog2(line: str) -> dict[str, int] | None:
    if not line.startswith("FLOG2,"):
        return None
    parts = line.split(",")[1:]
    if len(parts) != len(FLOG2_FIELDS):
        return None
    try:
        return {k: int(v) for k, v in zip(FLOG2_FIELDS, parts)}
    except ValueError:
        return None


def make_empty_row() -> dict[str, int]:
    row = {k: 0 for k in CSV_FIELDS[1:]}
    return row


def analyze_rows(rows: list[dict[str, int]]) -> list[str]:
    if not rows:
        return ["无有效采样行。"]

    lines: list[str] = []
    duration_s = max(0.0, (rows[-1]["now_ms"] - rows[0]["now_ms"]) / 1000.0)
    total_win = sum(r["win_samples"] for r in rows)
    online_all = sum(1 for r in rows if r["online_mask"] == 7)
    lines.append(
        f"- 采样概览: {len(rows)} 帧 (覆盖 {total_win} 个控制窗样本, 时长 {duration_s:.1f} s, "
        f"三轮同时在线 {online_all}/{len(rows)} 帧)"
    )

    spinups: list[tuple[int, int]] = []
    spin_start_ms: int | None = None
    spin_tgt = 0
    for idx, r in enumerate(rows):
        prev_en = rows[idx - 1]["enabled_mask"] if idx > 0 else 0
        if prev_en == 0 and r["enabled_mask"] == 7:
            spin_start_ms = r["now_ms"]
            spin_tgt = r["tgt_rpm"]
        if spin_start_ms is not None:
            if r["enabled_mask"] != 7:
                spin_start_ms = None
            elif r["ready_mask"] == 7:
                spinups.append((spin_tgt, r["now_ms"] - spin_start_ms))
                spin_start_ms = None
    if spinups:
        su_str = ", ".join(f"{t}RPM->{ms}ms" for t, ms in spinups)
        lines.append(f"- 起转耗时 (STOP->READY): {su_str}")

    steady_errs: dict[int, list[int]] = {1: [], 2: [], 3: []}
    for r in rows:
        if r["ready_mask"] == 7 and r["tgt_rpm"] >= 500:
            drop_max = max(r["tgt_rpm"] - r["min1"], r["tgt_rpm"] - r["min2"], r["tgt_rpm"] - r["min3"])
            if drop_max < 50:
                steady_errs[1].append(r["rpm1"] - r["tgt_rpm"])
                steady_errs[2].append(r["rpm2"] - r["tgt_rpm"])
                steady_errs[3].append(r["rpm3"] - r["tgt_rpm"])
    if steady_errs[1]:
        s_parts = [
            f"F{w}={statistics.mean(steady_errs[w]):+.1f}±{statistics.pstdev(steady_errs[w]):.1f}"
            for w in (1, 2, 3)
        ]
        lines.append("- 空载稳态转速偏差 (RPM): " + ", ".join(s_parts))

    shots: list[dict] = []
    n = len(rows)
    i = 0
    while i < n:
        r = rows[i]
        prev_idx = rows[i - 1]["indexes"] if i > 0 else r["indexes"]
        idx_inc = r["indexes"] - prev_idx
        tgt = r["tgt_rpm"]
        dip_now = (
            r["online_mask"] == 7
            and tgt >= 500
            and max(tgt - r["min1"], tgt - r["min2"], tgt - r["min3"]) >= 80
        )
        active_feed = idx_inc > 0 or r["f_state"] in (2, 3, 4)
        if not dip_now and not active_feed:
            i += 1
            continue

        j = i
        quiet = 0
        while j + 1 < n:
            nxt = rows[j + 1]
            nxt_prev_idx = rows[j]["indexes"]
            nxt_tgt = nxt["tgt_rpm"]
            nxt_dip = (
                nxt["online_mask"] == 7
                and nxt_tgt >= 500
                and max(nxt_tgt - nxt["min1"], nxt_tgt - nxt["min2"], nxt_tgt - nxt["min3"]) >= 60
            )
            nxt_feed = (nxt["indexes"] - nxt_prev_idx) > 0 or nxt["f_state"] in (2, 3, 4)
            if nxt_dip or nxt_feed:
                quiet = 0
                j += 1
            elif quiet == 0 and j + 2 < n:
                nxt2 = rows[j + 2]
                nxt2_dip = (
                    nxt2["online_mask"] == 7
                    and nxt2["tgt_rpm"] >= 500
                    and max(nxt2["tgt_rpm"] - nxt2["min1"], nxt2["tgt_rpm"] - nxt2["min2"], nxt2["tgt_rpm"] - nxt2["min3"]) >= 60
                )
                if nxt2_dip:
                    quiet = 1
                    j += 1
                else:
                    break
            else:
                break

        seg = rows[i : j + 1]
        base_tgt = max(x["tgt_rpm"] for x in seg)
        idx_delta = seg[-1]["indexes"] - prev_idx
        d1 = max(0, base_tgt - min(x["min1"] for x in seg))
        d2 = max(0, base_tgt - min(x["min2"] for x in seg))
        d3 = max(0, base_tgt - min(x["min3"] for x in seg))
        d_max = max(d1, d2, d3)
        iq1 = max(x["iqpk1"] for x in seg)
        iq2 = max(x["iqpk2"] for x in seg)
        iq3 = max(x["iqpk3"] for x in seg)
        sat_tot = sum(x["sat1"] + x["sat2"] + x["sat3"] for x in seg)
        feed_eff_pk = max(x["f_eff_pk_milli"] for x in seg)
        p_span = max(x["p_span_mrad"] for x in seg)
        p_err = max(x["p_err_pk_mrad"] for x in seg)
        p_ang = seg[0]["p_ang_mrad"]
        dur_ms = seg[-1]["now_ms"] - seg[0]["now_ms"] + seg[0]["win_samples"]

        dip_peaks = 0
        was_low = False
        for x in seg:
            dm = max(base_tgt - x["min1"], base_tgt - x["min2"], base_tgt - x["min3"])
            if not was_low and dm >= 80:
                dip_peaks += 1
                was_low = True
            elif was_low and dm < 40:
                was_low = False

        if idx_delta > 0 and d_max < 50:
            kind = "空发"
        elif dip_peaks >= 2:
            kind = "疑似双发"
        elif d_max >= 80:
            kind = "正常单发" if idx_delta > 0 else "被动出弹(点动/残弹)"
        else:
            kind = "拨盘动作(未达发弹门槛)"

        if d_max >= 60 or idx_delta > 0:
            shots.append({
                "t_ms": seg[0]["now_ms"],
                "tgt": base_tgt,
                "idx_delta": idx_delta,
                "d": (d1, d2, d3),
                "iq": (iq1, iq2, iq3),
                "sat_ms": sat_tot,
                "feed_eff": feed_eff_pk,
                "p_ang": p_ang,
                "p_span": p_span,
                "p_err": p_err,
                "dur_ms": dur_ms,
                "kind": kind,
            })
        i = j + 1

    if shots:
        normal_n = sum(1 for s in shots if s["kind"].startswith("正常单发"))
        empty_n = sum(1 for s in shots if s["kind"] == "空发")
        dbl_n = sum(1 for s in shots if "双发" in s["kind"])
        lines.append(
            f"- 发射事件总计 {len(shots)} 次: 正常单发={normal_n}, 空发={empty_n}, 疑似双发={dbl_n}"
        )
        for k, s in enumerate(shots, 1):
            lines.append(
                f"  - #{k} t={s['t_ms']}ms [{s['kind']}] tgt={s['tgt']} "
                f"掉速(F1/2/3)={s['d'][0]}/{s['d'][1]}/{s['d'][2]} RPM "
                f"峰值电流={s['iq'][0]}/{s['iq'][1]}/{s['iq'][2]} sat={s['sat_ms']}ms "
                f"拨盘峰值={s['feed_eff']}/1000({FEEDER_TORQUE_LIMIT_NM*s['feed_eff']/1000:.2f}Nm) "
                f"Pitch={s['p_ang']}mrad(晃动={s['p_span']},误峰值={s['p_err']})"
            )

        real_shots = [s for s in shots if s["kind"].startswith("正常单发") or s["kind"] == "被动出弹(点动/残弹)"]
        if real_shots:
            m1 = statistics.mean(s["d"][0] for s in real_shots)
            m2 = statistics.mean(s["d"][1] for s in real_shots)
            m3 = statistics.mean(s["d"][2] for s in real_shots)
            asym = max(m1, m2, m3) - min(m1, m2, m3)
            max_iq = max(max(s["iq"]) for s in real_shots)
            max_sat = max(s["sat_ms"] for s in real_shots)
            mean_feed = statistics.mean(s["feed_eff"] for s in real_shots)
            max_feed = max(s["feed_eff"] for s in real_shots)
            max_p_span = max(s["p_span"] for s in real_shots)
            max_p_err = max(s["p_err"] for s in real_shots)
            lines.append(
                f"- 三轮咬弹平均掉速: F1={m1:.0f}, F2={m2:.0f}, F3={m3:.0f} RPM (最大轮间差 {asym:.0f} RPM, "
                f"峰值电流 {max_iq}, 单发最大饱和 {max_sat} ms)"
            )
            lines.append(
                f"- 拨盘峰值出力: 平均 {mean_feed:.0f}/1000 ({FEEDER_TORQUE_LIMIT_NM*mean_feed/1000:.2f} Nm), "
                f"最高 {max_feed}/1000 ({FEEDER_TORQUE_LIMIT_NM*max_feed/1000:.2f} Nm)"
            )
            lines.append(
                f"- Pitch 后坐力响应: 最大晃动 {max_p_span} mrad ({max_p_span*0.0573:.2f}°), "
                f"最大误差 {max_p_err} mrad ({max_p_err*0.0573:.2f}°)"
            )
            lines.append("- 参数优化建议:")
            if asym >= 120:
                lines.append(
                    f"  - [机械/轮距] 三轮掉速极差达 {asym:.0f} RPM，优先检查掉速最小那轮的轮距贴合度。"
                )
            if max_sat >= 25 or max(m1, m2, m3) >= 400:
                lines.append(
                    "  - [摩擦轮 PID] 单发掉速偏深或电流饱和，可适当提高 kp（每次 +15%~20%）与 ki 加快恢复。"
                )
            elif max(m1, m2, m3) < 120 and max_iq < 5000:
                lines.append("  - [摩擦轮 PID] 咬弹掉速小且电流充裕，当前 PID 余量充足，可测试更高转速档。")
            if max_feed >= 750:
                lines.append(
                    f"  - [拨盘 4310] 单发推弹峰值已达 {max_feed}/1000（接近 850 堵转阈值），可适当提高力矩上限。"
                )
            if max_p_span >= 45:
                lines.append(
                    f"  - [Pitch 4310] 击发后坐力瞬态晃动 {max_p_span} mrad，可提高 Pitch kp/kv 抑制抬头点头。"
                )
    else:
        lines.append("- 暂未检测到实弹发射事件（等待供弹与摩擦轮 READY 后触发）。")

    jog_revs = sum(
        1 for idx, r in enumerate(rows)
        if r["jog_rev"] == 1 and (idx == 0 or rows[idx - 1]["jog_rev"] == 0)
    )
    jog_jams = sum(
        1 for idx, r in enumerate(rows)
        if r["jog_jam"] == 1 and (idx == 0 or rows[idx - 1]["jog_jam"] == 0)
    )
    if jog_revs or jog_jams:
        lines.append(f"- 点动堵转统计: 自动反转 {jog_revs} 次, 死卡锁死 {jog_jams} 次")
    return lines


def load_csv(path: Path) -> list[dict[str, int]]:
    rows: list[dict[str, int]] = []
    with path.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            rows.append({k: int(row[k]) for k in CSV_FIELDS[1:]})
    return rows


def run_analyze(csv_path: Path) -> int:
    rows = load_csv(csv_path)
    report = analyze_rows(rows)
    header = f"=== 实弹发射分析报告: {csv_path.name} ({len(rows)} 帧) ==="
    print(header)
    for line in report:
        print(line)
    md_path = csv_path.with_name(csv_path.stem + "_report.md")
    md_path.write_text(header + "\n\n" + "\n".join(report) + "\n", encoding="utf-8")
    print(f"报告已保存: {md_path}")
    return 0


class BtClient:
    def __init__(self, mac: str, channel: int) -> None:
        self.mac = mac
        self.channel = channel
        self.sock: socket.socket | None = None
        self.rx_buf = bytearray()
        self.legacy_mode = False

    def connect(self) -> None:
        self.close()
        s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
        s.settimeout(6.0)
        s.connect((self.mac, self.channel))
        s.settimeout(0.05)
        self.sock = s
        self.rx_buf.clear()
        self._drain_quiet(0.15)
        self.send("stream off\r\n")
        self._drain_quiet(0.2)

        # Probe compact `flog` command; fall back cleanly to log 2 + status polling on older firmware
        self.rx_buf.clear()
        self.send("flog\r\n")
        deadline = time.monotonic() + 0.6
        supported = False
        while time.monotonic() < deadline:
            for line in self.read_lines(0.05):
                if line.startswith("FLOG1,") or line.startswith("FLOG2,"):
                    supported = True
                    break
                if "[ERR] unknown command" in line:
                    supported = False
                    break
            if supported:
                break
        self.legacy_mode = not supported
        if self.legacy_mode:
            self.send("log period 400\r\nlog 2\r\nstream on\r\n")
        else:
            self.send("flog reset\r\n")

    def close(self) -> None:
        if self.sock is not None:
            try:
                if self.legacy_mode:
                    self.sock.sendall(b"log 1\r\nstream on\r\n")
                else:
                    self.sock.sendall(b"stream on\r\n")
                time.sleep(0.08)
            except OSError:
                pass
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    def send(self, text: str) -> None:
        if self.sock is None:
            raise OSError("not connected")
        self.sock.sendall(text.encode("ascii"))

    def _drain_quiet(self, wait_s: float) -> None:
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline and self.sock is not None:
            try:
                d = self.sock.recv(4096)
                if not d:
                    break
            except socket.timeout:
                pass
            except OSError:
                break

    def read_lines(self, wait_s: float = 0.05) -> list[str]:
        if self.sock is None:
            return []
        self.sock.settimeout(wait_s)
        try:
            d = self.sock.recv(4096)
            if not d:
                raise OSError("BT disconnected")
            self.rx_buf.extend(d)
        except socket.timeout:
            pass
        lines: list[str] = []
        while b"\n" in self.rx_buf:
            raw_line, _, rest = self.rx_buf.partition(b"\n")
            self.rx_buf[:] = rest
            line = raw_line.decode("utf-8", errors="replace").strip()
            if line:
                lines.append(line)
        return lines

    def query_flog(self, timeout_s: float = 0.35) -> tuple[dict[str, int], dict[str, int]] | None:
        self.send("flog\r\n")
        f1: dict[str, int] | None = None
        f2: dict[str, int] | None = None
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and self.sock is not None:
            for line in self.read_lines(0.05):
                p1 = parse_flog1(line)
                if p1 is not None:
                    f1 = p1
                else:
                    p2 = parse_flog2(line)
                    if p2 is not None:
                        f2 = p2
                if f1 is not None and f2 is not None and f1["seq"] == f2["seq"]:
                    return f1, f2
        return None


def emit_event_logs(merged: dict[str, int], prev_row: dict[str, int] | None, spin_start_ms: list[int | None]) -> None:
    if prev_row is None:
        print(
            f"[INIT t={merged['now_ms']}ms] rc={merged['rc_online']} CAN1_online=0x{merged['online_mask']:x} "
            f"feeder_state={merged['f_state']} fault={merged['f_fault']} "
            f"pitch={merged['p_ang_mrad']}mrad",
            flush=True,
        )
        return

    if merged["online_mask"] != prev_row["online_mask"]:
        print(
            f"[EVENT t={merged['now_ms']}ms] CAN1 在线掩码: "
            f"0x{prev_row['online_mask']:x} -> 0x{merged['online_mask']:x}",
            flush=True,
        )
    if merged["rc_online"] != prev_row["rc_online"]:
        print(
            f"[EVENT t={merged['now_ms']}ms] 遥控器状态: "
            f"{'在线' if merged['rc_online'] else '离线'}",
            flush=True,
        )
    if merged["enabled_mask"] == 7 and prev_row["enabled_mask"] == 0:
        spin_start_ms[0] = merged["now_ms"]
    if merged["ready_mask"] == 7 and prev_row["ready_mask"] != 7 and spin_start_ms[0] is not None:
        print(
            f"[EVENT t={merged['now_ms']}ms] 摩擦轮就绪 READY "
            f"(target={merged['tgt_rpm']} RPM, 起转={merged['now_ms'] - spin_start_ms[0]} ms)",
            flush=True,
        )
        spin_start_ms[0] = None
    if merged["gear"] != prev_row["gear"]:
        print(
            f"[EVENT t={merged['now_ms']}ms] 档位切换: "
            f"gear {prev_row['gear']} -> {merged['gear']} ({merged['tgt_rpm']} RPM)",
            flush=True,
        )

    idx_delta = merged["indexes"] - prev_row["indexes"]
    tgt = merged["tgt_rpm"]
    d1 = max(0, tgt - merged["min1"]) if tgt >= 500 else 0
    d2 = max(0, tgt - merged["min2"]) if tgt >= 500 else 0
    d3 = max(0, tgt - merged["min3"]) if tgt >= 500 else 0
    if idx_delta > 0 or (tgt >= 500 and merged["online_mask"] == 7 and max(d1, d2, d3) >= 100):
        tag = "空发?" if (idx_delta > 0 and max(d1, d2, d3) < 40) else "SHOT"
        print(
            f"[{tag} t={merged['now_ms']}ms] idx+{idx_delta} tgt={tgt} "
            f"掉速(F1/2/3)={d1}/{d2}/{d3}RPM iq={merged['iqpk1']}/{merged['iqpk2']}/{merged['iqpk3']} "
            f"拨盘={merged['f_eff_pk_milli']}/1000 Pitch={merged['p_ang_mrad']}mrad(Δ={merged['p_span_mrad']})",
            flush=True,
        )
    if merged["jog_rev"] == 1 and prev_row["jog_rev"] == 0:
        print(f"[EVENT t={merged['now_ms']}ms] 拨盘点动触发自动反转", flush=True)
    if merged["jog_jam"] == 1 and prev_row["jog_jam"] == 0:
        print(f"[EVENT t={merged['now_ms']}ms] 拨盘点动卡死保护!", flush=True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mac", default=DEFAULT_MAC)
    parser.add_argument("--channel", type=int, default=DEFAULT_CHANNEL)
    parser.add_argument("--interval-ms", type=int, default=125)
    parser.add_argument("--duration", type=float, default=0.0, help="Seconds (0 = until SIGINT/SIGTERM)")
    parser.add_argument("--analyze", type=Path, default=None, help="Analyze an existing CSV file and exit")
    args = parser.parse_args()

    if args.analyze is not None:
        return run_analyze(args.analyze)

    logs_dir = Path("logs")
    logs_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = logs_dir / f"fire_session_{stamp}.csv"
    latest_path = logs_dir / "fire_session_latest.csv"
    raw_path = logs_dir / f"fire_raw_{stamp}.log"
    raw_latest = logs_dir / "fire_raw_latest.log"

    stop_requested = False

    def handle_sig(_signum: int, _frame: object) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    client = BtClient(args.mac, args.channel)
    rows: list[dict[str, int]] = []
    prev_row: dict[str, int] | None = None
    spin_start_ms: list[int | None] = [None]

    # Legacy state accumulators
    cur = make_empty_row()
    fs_pending_seq: int | None = None
    fw_seen: set[int] = set()
    fa_mins: dict[int, int] = {}
    fa_iqpks: dict[int, int] = {}
    pitch_min_win: int | None = None
    pitch_max_win: int | None = None

    print(f"[BT_LOGGER] 启动 | 目标={args.mac} Ch={args.channel} | CSV={csv_path}", flush=True)

    with csv_path.open("w", newline="", encoding="utf-8") as f_csv, raw_path.open("w", encoding="utf-8") as f_raw:
        writer = csv.writer(f_csv)
        writer.writerow(CSV_FIELDS)
        f_csv.flush()
        shutil.copy2(csv_path, latest_path)

        t_start = time.monotonic()
        last_copy = t_start
        next_poll = t_start
        next_feed_poll = t_start
        next_pitch_poll = t_start

        while not stop_requested:
            if args.duration > 0.0 and time.monotonic() - t_start >= args.duration:
                break
            if client.sock is None:
                try:
                    client.connect()
                    mode_str = "Legacy(log2+feed+pitch)" if client.legacy_mode else "flog(1kHz窗)"
                    print(f"[BT_LOGGER] 蓝牙已连接 {args.mac} | 模式={mode_str}", flush=True)
                    now_conn = time.monotonic()
                    next_poll = now_conn
                    # Allow ~1.8s for FRMETA header (~3.5 KB at 3.2 KB/s) to drain before polling feed/pitch
                    next_feed_poll = now_conn + (1.8 if client.legacy_mode else 0.0)
                    next_pitch_poll = now_conn + (2.3 if client.legacy_mode else 0.0)
                except Exception as exc:
                    print(f"[BT_LOGGER] 重连等待 ({type(exc).__name__}: {exc})", flush=True)
                    time.sleep(1.5)
                    continue

            if not client.legacy_mode:
                now = time.monotonic()
                if now < next_poll:
                    time.sleep(min(0.02, next_poll - now))
                    continue
                next_poll = now + args.interval_ms / 1000.0
                try:
                    pair = client.query_flog()
                except OSError as exc:
                    print(f"[BT_LOGGER] 链路断开 ({exc}), 准备重连...", flush=True)
                    client.close()
                    time.sleep(0.5)
                    continue
                if pair is None:
                    continue
                f1, f2 = pair
                merged = dict(f1)
                for k in FLOG2_FIELDS[1:]:
                    merged[k] = f2[k]
                rows.append(merged)
                host_ts = f"{time.monotonic() - t_start:.3f}"
                writer.writerow([host_ts] + [merged[k] for k in CSV_FIELDS[1:]])
                f_csv.flush()
                if time.monotonic() - last_copy >= 1.0:
                    shutil.copy2(csv_path, latest_path)
                    last_copy = time.monotonic()
                emit_event_logs(merged, prev_row, spin_start_ms)
                prev_row = merged
                continue

            # Legacy mode: read stream lines + periodic feed/pitch queries
            now = time.monotonic()
            try:
                if now >= next_feed_poll:
                    client.send("feed status\r\n")
                    next_feed_poll = now + 0.65
                if now >= next_pitch_poll:
                    client.send("pitch status\r\n")
                    next_pitch_poll = now + 2.0
                lines = client.read_lines(0.05)
            except OSError as exc:
                print(f"[BT_LOGGER] 链路断开 ({exc}), 准备重连...", flush=True)
                client.close()
                time.sleep(0.5)
                continue

            for line in lines:
                f_raw.write(line + "\n")
                p = line.split(",")
                tag = p[0]
                if tag == "FS" and len(p) >= 21:
                    try:
                        fs_pending_seq = int(p[1])
                        cur["seq"] = fs_pending_seq
                        cur["now_ms"] = int(p[3])
                        cur["win_samples"] = 350
                        cur["fric_fault"] = int(p[9])
                        cur["enabled_mask"] = int(p[12])
                        cur["online_mask"] = int(p[13])
                        cur["ready_mask"] = int(p[14])
                        fw_seen.clear()
                    except ValueError:
                        fs_pending_seq = None
                elif tag == "FRRC" and len(p) >= 10:
                    try:
                        cur["rc_online"] = int(p[6])
                        cur["s1"] = int(p[8])
                        cur["s2"] = int(p[9])
                    except ValueError:
                        pass
                elif tag == "FRGEAR" and len(p) >= 8:
                    try:
                        cur["gear"] = int(p[5])
                        cur["tgt_rpm"] = int(round(float(p[7])))
                    except ValueError:
                        pass
                elif tag == "FW" and len(p) >= 21 and fs_pending_seq is not None:
                    try:
                        seq = int(p[1])
                        w = int(p[2])
                        if seq == fs_pending_seq and w in (1, 2, 3):
                            rpm = int(round(int(p[9]) / 1000.0))
                            iq = abs(int(p[13]))
                            sat = int(p[18])
                            cur[f"rpm{w}"] = rpm
                            cur[f"min{w}"] = fa_mins.pop(w, rpm)
                            cur[f"max{w}"] = rpm
                            cur[f"iqpk{w}"] = max(fa_iqpks.pop(w, iq), iq)
                            cur[f"sat{w}"] = sat
                            fw_seen.add(w)
                    except ValueError:
                        pass
                elif tag == "FA" and len(p) >= 16:
                    try:
                        w = int(p[2])
                        if w in (1, 2, 3):
                            fa_mins[w] = int(round(int(p[8]) / 1000.0))
                            fa_iqpks[w] = abs(int(p[15]))
                    except ValueError:
                        pass
                elif tag == "FE" and fs_pending_seq is not None and len(fw_seen) == 3:
                    merged = dict(cur)
                    if pitch_min_win is not None and pitch_max_win is not None:
                        merged["p_span_mrad"] = pitch_max_win - pitch_min_win
                    pitch_min_win = cur["p_ang_mrad"]
                    pitch_max_win = cur["p_ang_mrad"]
                    rows.append(merged)
                    host_ts = f"{time.monotonic() - t_start:.3f}"
                    writer.writerow([host_ts] + [merged[k] for k in CSV_FIELDS[1:]])
                    f_csv.flush()
                    emit_event_logs(merged, prev_row, spin_start_ms)
                    prev_row = merged
                    fs_pending_seq = None
                else:
                    m = FEEDER_STATE_RE.match(line)
                    if m:
                        cur["f_state"] = FEEDER_STATE_NAMES.get(m.group(1), 0)
                        cur["f_fault"] = int(m.group(2))
                        cur["indexes"] = int(m.group(3))
                        cur["f_eff_pk_milli"] = max(cur["f_eff_pk_milli"], abs(int(m.group(5)))) if prev_row and cur["indexes"] == prev_row["indexes"] else abs(int(m.group(5)))
                        continue
                    m = FEEDER_DRIVE_RE.match(line)
                    if m:
                        cur["f_ang_mrad"] = int(m.group(7))
                        cur["f_rate_pk_mrad_s"] = abs(int(m.group(8)))
                        cur["f_temp_C"] = int(round(int(m.group(9)) / 1000.0))
                        continue
                    m = FEEDER_JOG_RE.match(line)
                    if m:
                        cur["jog_act"] = int(m.group(1))
                        cur["jog_rev"] = int(m.group(2))
                        cur["jog_jam"] = int(m.group(3))
                        if cur["jog_act"]:
                            cur["f_eff_pk_milli"] = abs(int(m.group(5)))
                        continue
                    m = PITCH_ANGLE_RE.match(line)
                    if m:
                        ang = int(m.group(2))
                        cur["p_ang_mrad"] = ang
                        pitch_min_win = ang if pitch_min_win is None else min(pitch_min_win, ang)
                        pitch_max_win = ang if pitch_max_win is None else max(pitch_max_win, ang)
                        continue
                    m = PITCH_CTRL_RE.match(line)
                    if m:
                        cur["p_state"] = PITCH_STATE_NAMES.get(m.group(1), 0)
                        cur["p_tgt_mrad"] = int(m.group(4))
                        cur["p_trq_pk_mNm"] = abs(int(m.group(5)))
                        cur["p_fault"] = int(m.group(7), 16)
                        cur["p_err_pk_mrad"] = abs(cur["p_tgt_mrad"] - cur["p_ang_mrad"])

            if lines:
                f_raw.flush()
            if time.monotonic() - last_copy >= 2.0:
                shutil.copy2(csv_path, latest_path)
                shutil.copy2(raw_path, raw_latest)
                last_copy = time.monotonic()

    client.close()
    shutil.copy2(csv_path, latest_path)
    if raw_path.exists() and raw_path.stat().st_size > 0:
        shutil.copy2(raw_path, raw_latest)
    print(f"\n[BT_LOGGER] 录制结束, 共 {len(rows)} 帧 -> {csv_path}", flush=True)
    if rows:
        run_analyze(csv_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
