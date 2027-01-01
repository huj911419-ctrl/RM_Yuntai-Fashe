#!/usr/bin/env python3
"""All-in-one full-robot firing session recorder and analyzer (stdlib only).

Connects once over Bluetooth SPP (USART10, byte-paced TX to prevent UART ORE),
captures pre-fire `hw` / `gtune show` / `feed status` / `gimbal status`, switches
into `bt mode motor` (`MT1` + `MT2` synchronized by `seq`) to record RC, F1/F2/F3,
Feeder, Pitch, Yaw, and IMU telemetry during firing, prints live Chinese status
and instant shot/dip/fault alerts, restores `bt mode hw` on exit, captures post-fire
diagnostics, and saves a self-contained folder under `logs/fire_sessions/`:

    telemetry.csv   - Joined MT1+MT2 telemetry rows (with host_ts)
    raw.log         - Raw pre/post snapshots and stream lines
    summary.md      - Structured Markdown report for fast debugging / AI review
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import re
import signal
import socket
import statistics
import sys
import time
from datetime import datetime
from pathlib import Path

DEFAULT_MAC = "20:26:41:ED:CC:57"
DEFAULT_CHANNEL = 1
DEFAULT_PERIOD_MS = 80
OUT_ROOT = Path("logs") / "fire_sessions"

DEFAULT_COLS: dict[str, list[str]] = {
    "MT1": (
        "seq,t_ms,win,rc_on,s1,s2,ch0,ch1,whl,f_on,f_en,f_rdy,f_flt,tgt,"
        "r1,r2,r3,min1,min2,min3,iq1,iq2,iq3,sat,fd_st,fd_flt,fd_idx,fd_ang,fd_vel,fd_epk,fd_t"
    ).split(","),
    "MT2": (
        "seq,t_ms,win,ch0,ch1,g_en,g_run,g_flt,imu_ok,p_ref,p_imu,p_err,p_epk,"
        "p_mech,p_rate,p_rpk,p_trq,p_tpk,p_grav,p_t,y_ref,y_imu,y_err,y_epk,"
        "y_mech,y_wrate,y_jvel,y_base,y_vcmd,y_vpk,y_trq,y_tpk,y_mode,y_fc"
    ).split(","),
}

FEEDER_STATE_NAMES = {
    0: "DISABLED", 1: "READY", 2: "ADVANCE", 3: "REVERSE", 4: "SETTLE", 5: "FAULT",
}

UART_ERR_RE = re.compile(r"串口错(\d+)\(\+(\d+)\)\s*溢出(\d+)\s*掉线(\d+)次\(最长(\d+)ms\)")


def _to_int(row: dict[str, object], key: str, default: int = 0) -> int:
    val = row.get(key)
    if val is None or val == "":
        return default
    try:
        return int(val)  # type: ignore[arg-type]
    except ValueError:
        return default


def _drain(sock: socket.socket, timeout: float = 0.12) -> list[str]:
    out: list[str] = []
    sock.settimeout(timeout)
    buf = b""
    try:
        while True:
            chunk = sock.recv(4096)
            if not chunk:
                break
            buf += chunk
    except OSError:
        pass
    for line in buf.decode("utf-8", "replace").splitlines():
        s = line.strip()
        if s:
            out.append(s)
    return out


def _send_paced(sock: socket.socket, cmd: str, delay_s: float = 0.002) -> None:
    for b in (cmd + "\r\n").encode("ascii"):
        sock.sendall(bytes((b,)))
        time.sleep(delay_s)


def _query_lines(
    sock: socket.socket,
    cmd: str,
    wait: float = 1.8,
    stop_prefix: str | None = None,
    retries: int = 1,
) -> list[str]:
    last: list[str] = []
    for attempt in range(retries + 1):
        _drain(sock, 0.06)
        _send_paced(sock, cmd)
        buf = ""
        lines: list[str] = []
        deadline = time.time() + wait
        sock.settimeout(0.25)
        while time.time() < deadline:
            try:
                chunk = sock.recv(4096)
                if not chunk:
                    break
                buf += chunk.decode("utf-8", "replace")
            except socket.timeout:
                continue
            while "\n" in buf:
                ln, buf = buf.split("\n", 1)
                ln = ln.strip()
                if ln:
                    lines.append(ln)
                    if stop_prefix and ln.startswith(stop_prefix):
                        return lines
        last = lines
        if lines and (stop_prefix is None or any(l.startswith(stop_prefix) for l in lines)):
            return lines
        if attempt < retries:
            time.sleep(0.2)
    return last


def _capture_snapshot(sock: socket.socket, label: str) -> dict[str, list[str]]:
    _query_lines(sock, "stream off", wait=0.8, stop_prefix="[OK]")
    snap: dict[str, list[str]] = {}
    snap["hw"] = _query_lines(sock, "hw", wait=2.2, stop_prefix="--------------------------")
    if label == "pre":
        snap["gtune"] = _query_lines(sock, "gtune show", wait=1.8, stop_prefix="GTUNE_T,")
    snap["feed"] = _query_lines(sock, "feed status", wait=1.8, stop_prefix="FEEDER_STAGE,")
    snap["gimbal"] = _query_lines(sock, "gimbal status", wait=1.8, stop_prefix="GIMBAL_PORT,")
    snap["vision"] = _query_lines(sock, "vision status", wait=1.5, stop_prefix="VISION_CMD,")
    return snap


def _parse_kv_lines(lines: list[str]) -> dict[str, str]:
    kv: dict[str, str] = {}
    for ln in lines:
        for tok in ln.split(","):
            if "=" in tok:
                k, v = tok.split("=", 1)
                kv[k.strip()] = v.strip()
    return kv


def _parse_tag_row(line: str, cols_map: dict[str, list[str]]) -> tuple[str, dict[str, int]] | None:
    parts = line.split(",")
    tag = parts[0]
    cols = cols_map.get(tag)
    if not cols or len(parts) - 1 != len(cols):
        return None
    try:
        return tag, {k: int(v) for k, v in zip(cols, parts[1:])}
    except ValueError:
        return None


def _parse_uart_stats(lines: list[str]) -> dict[str, int] | None:
    for ln in lines:
        m = UART_ERR_RE.search(ln)
        if m:
            return {
                "err": int(m.group(1)),
                "ovf": int(m.group(3)),
                "drop_cnt": int(m.group(4)),
                "drop_max_ms": int(m.group(5)),
            }
    return None


def _extract_shots(rows: list[dict[str, object]]) -> list[dict[str, int]]:
    """Detect real shot events (ignores friction wheel spin-up frames)."""
    shots: list[dict[str, int]] = []
    if not rows:
        return shots

    prev_idx = _to_int(rows[0], "fd_idx")
    shot_indices: list[int] = []
    last_dip_k = -999
    for k in range(1, len(rows)):
        r = rows[k]
        cur_idx = _to_int(r, "fd_idx")
        tgt = _to_int(r, "tgt")
        max_dip = max(
            (tgt - _to_int(r, f"min{i}")) if tgt >= 500 else 0
            for i in (1, 2, 3)
        )
        # Only treat a friction dip as a real shot if wheels were already spun up
        # within 400 RPM of target in the preceding 3 frames, or feeder/current spiked.
        pre_win = rows[max(0, k - 3):k]
        spun_up = any(
            _to_int(x, "f_rdy") == 7
            or (_to_int(x, "tgt") >= 500 and max(_to_int(x, f"r{i}") for i in (1, 2, 3)) >= _to_int(x, "tgt") - 400)
            for x in pre_win
        )
        high_load = _to_int(r, "iq1") >= 5000 or abs(_to_int(r, "fd_vel")) >= 500
        if cur_idx > prev_idx:
            shot_indices.append(k)
            prev_idx = cur_idx
            last_dip_k = k
        elif max_dip >= 180 and _to_int(r, "f_en") == 7 and (spun_up or high_load) and (k - last_dip_k) >= 4:
            # Bite-brake / prestage can trigger a projectile dip without incrementing fd_idx.
            shot_indices.append(k)
            last_dip_k = k

    for n, k in enumerate(shot_indices, start=1):
        lo = max(0, k - 3)
        hi = min(len(rows), k + 7)
        win = rows[lo:hi]
        tgt = _to_int(rows[k], "tgt")
        dips = [
            max(0, tgt - min(_to_int(x, f"min{i}") for x in win)) if tgt >= 500 else 0
            for i in (1, 2, 3)
        ]
        iq_pks = [max(abs(_to_int(x, f"iq{i}")) for x in win) for i in (1, 2, 3)]
        fd_epk = max(abs(_to_int(x, "fd_epk")) for x in win)
        fd_vel = max(abs(_to_int(x, "fd_vel")) for x in win)
        p_epk = max(abs(_to_int(x, "p_epk")) for x in win)
        y_epk = max(abs(_to_int(x, "y_epk")) for x in win)
        p_tpk = max(abs(_to_int(x, "p_tpk")) for x in win)
        sat_cnt = sum(1 for x in win if _to_int(x, "sat") != 0)
        shots.append({
            "shot": n,
            "t_ms": _to_int(rows[k], "t_ms"),
            "idx": _to_int(rows[k], "fd_idx"),
            "tgt": tgt,
            "dip1": dips[0],
            "dip2": dips[1],
            "dip3": dips[2],
            "iq1": iq_pks[0],
            "iq2": iq_pks[1],
            "iq3": iq_pks[2],
            "fd_epk": fd_epk,
            "fd_vel": fd_vel,
            "p_epk": p_epk,
            "y_epk": y_epk,
            "p_tpk": p_tpk,
            "p_imu": _to_int(rows[k], "p_imu"),
            "p_mech": _to_int(rows[k], "p_mech"),
            "y_imu": _to_int(rows[k], "y_imu"),
            "sat": sat_cnt,
        })
    return shots


def _build_summary(
    rows: list[dict[str, object]],
    pre: dict[str, list[str]] | None,
    post: dict[str, list[str]] | None,
    tag: str,
    period_ms: int,
) -> str:
    lines: list[str] = []
    title_tag = f" ({tag})" if tag else ""
    lines.append(f"# 发射全量数据记录报告{title_tag}")
    lines.append("")
    lines.append(f"- 采样周期请求: `{period_ms} ms` ({1000.0 / max(1, period_ms):.1f} Hz `MT1+MT2` 同步帧)")
    if not rows:
        lines.append("- **无有效 `MT1+MT2` 数据行。**")
    else:
        t0 = _to_int(rows[0], "t_ms")
        t1 = _to_int(rows[-1], "t_ms")
        dur_s = max(0.0, (t1 - t0) / 1000.0)
        win_sum = sum(_to_int(r, "win") for r in rows)
        dts = [_to_int(rows[i], "t_ms") - _to_int(rows[i - 1], "t_ms") for i in range(1, len(rows))]
        dt_med = statistics.median(dts) if dts else 0
        rc_drops = sum(1 for r in rows if _to_int(r, "rc_on") == 0)
        imu_bad = sum(1 for r in rows if _to_int(r, "imu_ok") == 0)
        fric_flt_rows = sum(1 for r in rows if _to_int(r, "f_flt") != 0)
        fd_flt_rows = sum(1 for r in rows if _to_int(r, "fd_flt") != 0)
        g_flt_rows = sum(1 for r in rows if _to_int(r, "g_flt") != 0)
        sat_rows = sum(1 for r in rows if _to_int(r, "sat") != 0)
        f_en_rows = sum(1 for r in rows if _to_int(r, "f_en") == 7)
        f_rdy_rows = sum(1 for r in rows if _to_int(r, "f_rdy") != 0)
        max_fd_t = max(_to_int(r, "fd_t") for r in rows)
        max_p_t = max(_to_int(r, "p_t") for r in rows)
        max_p_epk = max(abs(_to_int(r, "p_epk")) for r in rows)
        max_y_epk = max(abs(_to_int(r, "y_epk")) for r in rows)
        max_y_vpk = max(abs(_to_int(r, "y_vpk")) for r in rows)
        max_p_tpk = max(abs(_to_int(r, "p_tpk")) for r in rows)

        lines.append(f"- 有效同步帧: **{len(rows)} 帧** (覆盖 {win_sum} 个控制窗样本, 时长 `{dur_s:.2f} s`, 帧间隔中位 `{dt_med:.0f} ms`)")
        lines.append(f"- 摩擦轮使能/就绪帧: `{f_en_rows}/{len(rows)}` / `{f_rdy_rows}/{len(rows)}` | 饱和帧: `{sat_rows}`")
        lines.append(f"- 异常计数(帧): 遥控离线 `{rc_drops}` | IMU 异常 `{imu_bad}` | 摩擦轮故障 `{fric_flt_rows}` | 拨盘故障 `{fd_flt_rows}` | 云台故障 `{g_flt_rows}`")
        lines.append(f"- 全程峰值: Pitch 误差 `{max_p_epk} mrad` / 力矩 `{max_p_tpk} mNm` / 温度 `{max_p_t} ℃` | Yaw 误差 `{max_y_epk} mrad` / 指令速 `{max_y_vpk} mrad/s` | 拨盘温度 `{max_fd_t} ℃`")

        shots = _extract_shots(rows)
        lines.append("")
        lines.append(f"## 发射事件汇总 (检测到 {len(shots)} 次)")
        if not shots:
            lines.append("- 本次记录未检测到拨盘步进递增或 `≥180 RPM` 摩擦轮跌速事件。")
        else:
            lines.append("| # | `t_ms` | `fd_idx` | 目标 RPM | F1 跌速 | F2 跌速 | F3 跌速 | iq1/2/3 峰 | 拨盘峰力矩(milli) | 拨盘峰速(mrad/s) | Pitch 峰误 | Yaw 峰误 | Pitch 峰力矩 | sat 帧 |")
            lines.append("|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|")
            for s in shots:
                lines.append(
                    f"| {s['shot']} | {s['t_ms']} | {s['idx']} | {s['tgt']} | "
                    f"-{s['dip1']} | -{s['dip2']} | -{s['dip3']} | "
                    f"{s['iq1']}/{s['iq2']}/{s['iq3']} | {s['fd_epk']} | {s['fd_vel']} | "
                    f"{s['p_epk']} | {s['y_epk']} | {s['p_tpk']} | {s['sat']} |"
                )
            d_spread = [max(s["dip1"], s["dip2"], s["dip3"]) - min(s["dip1"], s["dip2"], s["dip3"]) for s in shots]
            lines.append("")
            lines.append(
                f"- 三轮跌速最大极差: 平均 `{statistics.mean(d_spread):.0f} RPM` / 最大 `{max(d_spread)} RPM` "
                f"| Pitch 扰动峰 `{max(s['p_epk'] for s in shots)} mrad` | Yaw 扰动峰 `{max(s['y_epk'] for s in shots)} mrad`"
            )

        # Gimbal hold & scatter diagnostics (key metrics for grouping tightness)
        rdy_rows = [r for r in rows if _to_int(r, "f_rdy") == 7 and _to_int(r, "g_en") == 3]
        lines.append("")
        lines.append("## 云台定姿稳定性评估（弹道散布关键指标）")
        if rdy_rows:
            p_diff = [_to_int(r, "p_imu") - _to_int(r, "p_mech") for r in rdy_rows]
            drift_mrad = max(p_diff) - min(p_diff)
            drift_deg = drift_mrad * 180.0 / (math.pi * 1000.0)
            lines.append(
                f"- 摩擦轮转满期间 `P_imu - P_mech` 漂移跨度: **`{drift_mrad} mrad` (`{drift_deg:.2f}°`, "
                f"5 m 处约 `{drift_mrad * 0.5:.1f} cm`)** （正常 `< 5 mrad`，偏大说明高频震动骗了 IMU 姿态）"
            )
        else:
            lines.append("- 本次无摩擦轮就绪+云台闭环重叠帧。")
        if len(shots) >= 2:
            pm = [s["p_mech"] for s in shots]
            pi = [s["p_imu"] for s in shots]
            yi = [s["y_imu"] for s in shots]
            pm_span = max(pm) - min(pm)
            pi_span = max(pi) - min(pi)
            yi_span = max(yi) - min(yi)
            lines.append(
                f"- 击发瞬间真实枪管 `P_mech` 跨度: **`{pm_span} mrad` (`{pm_span * 180.0 / (math.pi * 1000.0):.2f}°`, "
                f"5 m 处纵向散布 ≈ `{pm_span * 0.5:.1f} cm`)**"
            )
            lines.append(
                f"- 击发瞬间 `P_imu` 跨度: `{pi_span} mrad` (`{pi_span * 180.0 / (math.pi * 1000.0):.2f}°`) "
                f"| `Y_imu` 跨度: **`{yi_span} mrad` (`{yi_span * 180.0 / (math.pi * 1000.0):.2f}°`, "
                f"5 m 处横向散布 ≈ `{yi_span * 0.5:.1f} cm`)**"
            )
            lines.append(
                f"- 击发后最大反冲峰: Pitch `{max(s['p_epk'] for s in shots)} mrad` (`{max(s['p_epk'] for s in shots) * 180.0 / (math.pi * 1000.0):.2f}°`) "
                f"| Yaw `{max(s['y_epk'] for s in shots)} mrad` (`{max(s['y_epk'] for s in shots) * 180.0 / (math.pi * 1000.0):.2f}°`)"
            )

    if (pre and pre.get("vision")) or (post and post.get("vision")):
        v_pre = _parse_kv_lines(pre.get("vision", [])) if pre else {}
        v_post = _parse_kv_lines(post.get("vision", [])) if post else {}
        v_cur = v_post or v_pre
        lines.append("")
        lines.append("## MiniPC 视觉与自动发射统计")
        lines.append(
            f"- 链路: `{v_cur.get('link', '?')}` `{v_cur.get('baud', '?')} bps` | "
            f"`mode={v_cur.get('mode', '?')}` `track={v_cur.get('track', '?')}` "
            f"`lvl={v_cur.get('lvl', '?')}` `rc={v_cur.get('rc', '?')}` "
            f"`fire_en={v_cur.get('fire_en', '?')}`"
        )
        if v_pre and v_post:
            def _dv(key: str) -> str:
                try:
                    return f"+{int(v_post[key]) - int(v_pre[key])} (总 {v_post[key]})"
                except (KeyError, ValueError):
                    return v_post.get(key, "?")
            lines.append(
                f"- 本次增量: `rx_cc` {_dv('rx_cc')} | `rx_bad` {_dv('rx_bad')} | "
                f"`tx_imu` {_dv('tx_imu')} | `auto_shots` {_dv('auto_shots')} | `blocked` {_dv('blocked')}"
            )
        else:
            lines.append(
                f"- 累计计数: `rx_cc={v_cur.get('rx_cc', '?')}` | `rx_bad={v_cur.get('rx_bad', '?')}` | "
                f"`tx_imu={v_cur.get('tx_imu', '?')}` | `auto_shots={v_cur.get('auto_shots', '?')}` | "
                f"`blocked={v_cur.get('blocked', '?')}`"
            )

    if pre:
        lines.append("")
        lines.append("## 发射前参数与状态 (`pre`)")
        if pre.get("gtune"):
            lines.append("```text")
            lines.extend(pre["gtune"])
            lines.append("```")
        if pre.get("hw"):
            lines.append("```text")
            lines.extend(pre["hw"])
            lines.append("```")

    if post:
        lines.append("")
        lines.append("## 发射后体检与增量 (`post`)")
        if pre and pre.get("hw") and post.get("hw"):
            u0 = _parse_uart_stats(pre["hw"])
            u1 = _parse_uart_stats(post["hw"])
            if u0 and u1:
                lines.append(
                    f"- **UART5 增量**: 串口错 `+{u1['err'] - u0['err']}` | 溢出 `+{u1['ovf'] - u0['ovf']}` "
                    f"| 掉线 `+{u1['drop_cnt'] - u0['drop_cnt']}` 次 (最长 `{u1['drop_max_ms']} ms`)"
                )
        for key in ("hw", "feed", "gimbal", "vision"):
            if post.get(key):
                lines.append(f"### `{key}`")
                lines.append("```text")
                lines.extend(post[key])
                lines.append("```")

    lines.append("")
    return "\n".join(lines)


def _format_live_line(r: dict[str, object]) -> str:
    fd_st = FEEDER_STATE_NAMES.get(_to_int(r, "fd_st"), str(_to_int(r, "fd_st")))
    return (
        f"[LIVE] t={_to_int(r, 't_ms'):7d} | RC={_to_int(r, 'rc_on')} S1={_to_int(r, 's1')} "
        f"| F={_to_int(r, 'r1'):4d}/{_to_int(r, 'r2'):4d}/{_to_int(r, 'r3'):4d} (tgt {_to_int(r, 'tgt')}) "
        f"| 拨盘={fd_st:7s} idx={_to_int(r, 'fd_idx')} "
        f"| P={_to_int(r, 'p_imu'):5d}(e{_to_int(r, 'p_err'):+4d}) "
        f"| Y={_to_int(r, 'y_imu'):5d}(e{_to_int(r, 'y_err'):+4d}) "
        f"| flt={_to_int(r, 'f_flt')}/{_to_int(r, 'fd_flt')}/0x{_to_int(r, 'g_flt'):x} imu={_to_int(r, 'imu_ok')}"
    )


def _analyze_path(target: Path) -> int:
    csv_path = target / "telemetry.csv" if target.is_dir() else target
    if not csv_path.is_file():
        print(f"[ERR] 找不到 CSV 文件: {csv_path}", file=sys.stderr)
        return 1
    with csv_path.open("r", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    print(_build_summary(rows, None, None, csv_path.parent.name, DEFAULT_PERIOD_MS))
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mac", default=DEFAULT_MAC)
    parser.add_argument("--channel", type=int, default=DEFAULT_CHANNEL)
    parser.add_argument("--period", type=int, default=DEFAULT_PERIOD_MS, help="Motor telemetry period in ms (min 80)")
    parser.add_argument("--duration", type=float, default=0.0, help="Recording seconds (0 = until Ctrl+C)")
    parser.add_argument("--tag", default="", help="Optional session folder label")
    parser.add_argument("--analyze", type=Path, default=None, help="Offline analyze existing session dir or CSV")
    args = parser.parse_args()

    if args.analyze is not None:
        return _analyze_path(args.analyze)

    stop_flag = [False]

    def _on_sig(_sig: int, _frame: object) -> None:
        stop_flag[0] = True

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    safe_tag = re.sub(r"[^A-Za-z0-9_-]+", "_", args.tag.strip()).strip("_")
    folder_name = f"{stamp}_{safe_tag}" if safe_tag else stamp
    out_dir = OUT_ROOT / folder_name
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / "telemetry.csv"
    raw_path = out_dir / "raw.log"
    sum_path = out_dir / "summary.md"

    print(f"[REC] 正在连接蓝牙 {args.mac} (ch={args.channel}) ...", flush=True)
    sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    sock.settimeout(10.0)
    try:
        sock.connect((args.mac, args.channel))
    except OSError as exc:
        print(f"[ERR] 蓝牙连接失败: {exc}", file=sys.stderr)
        return 1

    cols_map = {k: list(v) for k, v in DEFAULT_COLS.items()}
    pending_mt1: dict[int, dict[str, int]] = {}
    rows: list[dict[str, object]] = []
    pre_snap: dict[str, list[str]] = {}
    post_snap: dict[str, list[str]] = {}
    raw_lines: list[str] = []

    try:
        _drain(sock, 0.25)
        pre_snap = _capture_snapshot(sock, "pre")
        raw_lines.append("=== PRE SNAPSHOT ===")
        for k, v in pre_snap.items():
            raw_lines.append(f"--- {k} ---")
            raw_lines.extend(v)

        period = max(80, int(args.period))
        _query_lines(sock, "bt mode motor", wait=1.0, stop_prefix="[OK]")
        time.sleep(0.08)
        _query_lines(sock, f"bt period {period}", wait=1.0, stop_prefix="[OK]")
        time.sleep(0.08)
        _query_lines(sock, "stream on", wait=0.8, stop_prefix="[OK]")

        print(f"[REC] 开始记录全机发射数据 -> {out_dir} (按 Ctrl+C 结束并生成报告)", flush=True)
        rx_buf = bytearray()
        t_start = time.monotonic()
        last_live = 0.0
        prev_idx: int | None = None
        prev_fault = (0, 0, 0, 1)
        last_dip_t = -9999
        csv_fields: list[str] = []
        csv_writer: csv.DictWriter[str] | None = None

        with csv_path.open("w", newline="", encoding="utf-8") as f_csv:
            sock.settimeout(0.25)
            raw_lines.append("=== MOTOR STREAM ===")
            while not stop_flag[0]:
                if args.duration > 0.0 and (time.monotonic() - t_start) >= args.duration:
                    break
                try:
                    chunk = sock.recv(4096)
                    if not chunk:
                        print("[REC] 蓝牙连接已断开，停止记录。", flush=True)
                        break
                except socket.timeout:
                    continue
                except OSError as exc:
                    print(f"[REC] 接收异常: {exc}", flush=True)
                    break

                rx_buf.extend(chunk)
                while b"\n" in rx_buf:
                    raw_b, _, rest = rx_buf.partition(b"\n")
                    rx_buf = bytearray(rest)
                    line = raw_b.decode("utf-8", "replace").strip()
                    if not line:
                        continue
                    raw_lines.append(line)
                    if line.startswith("MTCOLS,"):
                        parts = line.split(",")
                        if len(parts) >= 3:
                            cols_map[parts[1]] = parts[2:]
                        continue
                    parsed = _parse_tag_row(line, cols_map)
                    if parsed is None:
                        continue
                    tag, data = parsed
                    if tag == "MT1":
                        pending_mt1[data["seq"]] = data
                        if len(pending_mt1) > 24:
                            del pending_mt1[min(pending_mt1.keys())]
                        continue
                    if tag != "MT2":
                        continue
                    mt1 = pending_mt1.pop(data["seq"], None)
                    if mt1 is None:
                        continue
                    merged: dict[str, object] = {"host_ts": f"{time.monotonic() - t_start:.3f}"}
                    for k, v in mt1.items():
                        merged[k] = v
                    for k, v in data.items():
                        if k not in merged:
                            merged[k] = v
                    if csv_writer is None:
                        csv_fields = list(merged.keys())
                        csv_writer = csv.DictWriter(f_csv, fieldnames=csv_fields)
                        csv_writer.writeheader()
                    csv_writer.writerow(merged)
                    rows.append(merged)

                    # Instant event alerts
                    t_ms = _to_int(merged, "t_ms")
                    cur_idx = _to_int(merged, "fd_idx")
                    tgt = _to_int(merged, "tgt")
                    dips = [
                        (tgt - _to_int(merged, f"min{i}")) if tgt >= 500 else 0
                        for i in (1, 2, 3)
                    ]
                    if prev_idx is not None and cur_idx > prev_idx:
                        print(
                            f"  >> [发射 #{cur_idx}] t={t_ms} | 跌速 -{dips[0]}/-{dips[1]}/-{dips[2]} RPM "
                            f"| 拨盘峰力={_to_int(merged, 'fd_epk')} | Pitch误={_to_int(merged, 'p_epk')}mrad "
                            f"| Yaw误={_to_int(merged, 'y_epk')}mrad",
                            flush=True,
                        )
                        last_dip_t = t_ms
                    elif max(dips) >= 180 and _to_int(merged, "f_en") == 7 and (t_ms - last_dip_t) >= 300:
                        print(
                            f"  >> [跌速事件] t={t_ms} | 跌速 -{dips[0]}/-{dips[1]}/-{dips[2]} RPM "
                            f"| iq={_to_int(merged, 'iq1')}/{_to_int(merged, 'iq2')}/{_to_int(merged, 'iq3')} "
                            f"| Pitch误={_to_int(merged, 'p_epk')}mrad | Yaw误={_to_int(merged, 'y_epk')}mrad",
                            flush=True,
                        )
                        last_dip_t = t_ms
                    prev_idx = cur_idx

                    cur_fault = (
                        _to_int(merged, "f_flt"),
                        _to_int(merged, "fd_flt"),
                        _to_int(merged, "g_flt"),
                        _to_int(merged, "imu_ok"),
                    )
                    if cur_fault != prev_fault:
                        if cur_fault != (0, 0, 0, 1):
                            print(
                                f"  !! [异常变化] t={t_ms} f_flt={cur_fault[0]} fd_flt={cur_fault[1]} "
                                f"g_flt=0x{cur_fault[2]:x} imu_ok={cur_fault[3]}",
                                flush=True,
                            )
                        prev_fault = cur_fault

                    now = time.monotonic()
                    if (now - last_live) >= 1.0:
                        last_live = now
                        print(_format_live_line(merged), flush=True)
            f_csv.flush()

        # Always try to restore bt mode hw and capture post-fire diagnostics.
        try:
            _query_lines(sock, "bt mode hw", wait=1.0, stop_prefix="[OK]")
            time.sleep(0.08)
            post_snap = _capture_snapshot(sock, "post")
            _query_lines(sock, "stream on", wait=0.6, stop_prefix="[OK]")
        except OSError as exc:
            raw_lines.append(f"=== POST SNAPSHOT FAILED: {exc} ===")
        if post_snap:
            raw_lines.append("=== POST SNAPSHOT ===")
            for k, v in post_snap.items():
                raw_lines.append(f"--- {k} ---")
                raw_lines.extend(v)
    finally:
        try:
            sock.close()
        except OSError:
            pass

    raw_path.write_text("\n".join(raw_lines) + "\n", encoding="utf-8")
    summary = _build_summary(rows, pre_snap, post_snap, safe_tag, max(80, int(args.period)))
    sum_path.write_text(summary, encoding="utf-8")

    latest_link = OUT_ROOT / "latest"
    try:
        if latest_link.is_symlink() or latest_link.exists():
            latest_link.unlink()
        os.symlink(out_dir.name, latest_link)
    except OSError:
        pass

    print("\n" + summary, flush=True)
    print(f"[REC] 已保存:\n  - {csv_path}\n  - {sum_path}\n  - {raw_path}\n  - {latest_link}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
