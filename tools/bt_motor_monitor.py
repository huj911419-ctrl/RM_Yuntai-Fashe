#!/usr/bin/env python3
"""Second Bluetooth telemetry monitor & offline tuning analyzer (stdlib only).

Connects to the board's USART10 Bluetooth SPP bridge, switches it into the
second telemetry mode (`bt mode motor|gimbal|pitch|yaw|fric|feeder`), captures
`MTHDR` / `MTCOLS` / `MTPARAM_*` and CSV frames (joining `MT1`+`MT2` by `seq`
in `motor` mode), restores `bt mode hw` on exit (unless `--keep-mode`), and
prints a concise per-motor tuning summary.
"""

from __future__ import annotations

import argparse
import csv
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

DEFAULT_COLS: dict[str, list[str]] = {
    "MT1": "seq,t_ms,win,rc_on,s1,s2,ch0,ch1,whl,f_on,f_en,f_rdy,f_flt,tgt,r1,r2,r3,min1,min2,min3,iq1,iq2,iq3,sat,fd_st,fd_flt,fd_idx,fd_ang,fd_vel,fd_epk,fd_t".split(","),
    "MT2": "seq,t_ms,win,ch0,ch1,g_en,g_run,g_flt,imu_ok,p_ref,p_imu,p_err,p_epk,p_mech,p_rate,p_rpk,p_trq,p_tpk,p_grav,p_t,y_ref,y_imu,y_err,y_epk,y_mech,y_wrate,y_jvel,y_base,y_vcmd,y_vpk,y_trq,y_tpk,y_mode,y_fc".split(","),
    "MTP": "seq,t_ms,win,ch1,g_en,g_flt,p_ref,p_imu,p_err,p_epk,p_mech,p_rate,p_rpk,p_trq,p_tpk,p_grav,p_t".split(","),
    "MTY": "seq,t_ms,win,ch0,g_en,g_flt,y_ref,y_imu,y_err,y_epk,y_mech,y_wrate,y_jvel,y_base,y_vcmd,y_vpk,y_trq,y_tpk,y_mode,y_fc".split(","),
    "MTF": "seq,t_ms,win,s1,s2,whl,f_en,f_rdy,f_flt,tgt,r1,r2,r3,min1,min2,min3,iq1,iq2,iq3,sat1,sat2,sat3,t1,t2,t3".split(","),
    "MTD": "seq,t_ms,win,whl,fd_st,fd_flt,fd_pre,fd_jog,fd_rev,fd_jam,fd_idx,fd_ang,fd_vel,fd_vpk,fd_eff,fd_epk,fd_t,f_rdy,max_dip".split(","),
}

DATA_TAGS = set(DEFAULT_COLS.keys())


def _to_int(row: dict[str, object], key: str, default: int = 0) -> int:
    val = row.get(key)
    if val is None or val == "":
        return default
    try:
        return int(val)  # type: ignore[arg-type]
    except ValueError:
        return default


def _to_float(row: dict[str, object], key: str, default: float = 0.0) -> float:
    val = row.get(key)
    if val is None or val == "":
        return default
    try:
        return float(val)  # type: ignore[arg-type]
    except ValueError:
        return default


def _parse_tag_row(line: str, cols_map: dict[str, list[str]]) -> tuple[str, dict[str, int]] | None:
    parts = line.split(",")
    tag = parts[0]
    cols = cols_map.get(tag)
    if cols is None or len(parts) - 1 != len(cols):
        return None
    try:
        return tag, {k: int(v) for k, v in zip(cols, parts[1:])}
    except ValueError:
        return None


def _summarize_rows(rows: list[dict[str, object]]) -> list[str]:
    if not rows:
        return ["无有效遥测数据行。"]

    lines: list[str] = []
    seqs = [_to_int(r, "seq", -1) for r in rows]
    valid_seqs = [s for s in seqs if s >= 0]
    dropped = 0
    if len(valid_seqs) >= 2:
        span = valid_seqs[-1] - valid_seqs[0] + 1
        if span >= len(valid_seqs):
            dropped = span - len(valid_seqs)
    t_vals = [_to_int(r, "t_ms") for r in rows]
    dur_s = max(0.0, (t_vals[-1] - t_vals[0]) / 1000.0) if len(t_vals) >= 2 else 0.0
    hz = ((len(rows) - 1) / dur_s) if dur_s > 0.0 else 0.0
    lines.append(
        f"- 采样概览: {len(rows)} 帧 | 时长 {dur_s:.2f} s | 有效频率 {hz:.1f} Hz | 丢失序号 {dropped}"
    )

    sample0 = rows[0]

    if "p_err" in sample0:
        p_errs = [abs(_to_int(r, "p_err")) for r in rows]
        p_epks = [_to_int(r, "p_epk") for r in rows]
        p_rpks = [_to_int(r, "p_rpk") for r in rows]
        p_tpks = [_to_int(r, "p_tpk") for r in rows]
        p_gravs = [_to_int(r, "p_grav") for r in rows]
        p_t = max(_to_int(r, "p_t") for r in rows)
        p_en = sum(1 for r in rows if (_to_int(r, "g_en") & 2) != 0)
        lines.append(
            f"- Pitch(DM4310): 闭环 {p_en}/{len(rows)} 帧 | "
            f"|err| 均={statistics.mean(p_errs):.1f} 峰={max(p_epks)} mrad | "
            f"|rate| 峰={max(p_rpks)} mrad/s | |trq| 峰={max(p_tpks)} mNm | "
            f"grav 均={statistics.mean(p_gravs):.0f} mNm | 最高温={p_t}℃"
        )

    if "y_err" in sample0:
        y_errs = [abs(_to_int(r, "y_err")) for r in rows]
        y_epks = [_to_int(r, "y_epk") for r in rows]
        y_vpks = [_to_int(r, "y_vpk") for r in rows]
        y_bases = [abs(_to_int(r, "y_base")) for r in rows]
        y_tpks = [_to_int(r, "y_tpk") for r in rows]
        y_fcs = sorted({_to_int(r, "y_fc") for r in rows if _to_int(r, "y_fc") != 0})
        y_en = sum(1 for r in rows if (_to_int(r, "g_en") & 1) != 0)
        fc_txt = ",".join(f"0x{fc:02x}" for fc in y_fcs) if y_fcs else "无"
        lines.append(
            f"- Yaw(HT5036):   闭环 {y_en}/{len(rows)} 帧 | "
            f"|err| 均={statistics.mean(y_errs):.1f} 峰={max(y_epks)} mrad | "
            f"|vcmd| 峰={max(y_vpks)} mrad/s | |base| 峰={max(y_bases)} mrad/s | "
            f"|trq| 峰={max(y_tpks)} mNm | 电机错={fc_txt}"
        )

    if "r1" in sample0 and "tgt" in sample0:
        steady = [r for r in rows if _to_int(r, "f_rdy") == 7 and _to_int(r, "tgt") >= 500]
        if steady:
            e1 = statistics.mean(_to_int(r, "r1") - _to_int(r, "tgt") for r in steady)
            e2 = statistics.mean(_to_int(r, "r2") - _to_int(r, "tgt") for r in steady)
            e3 = statistics.mean(_to_int(r, "r3") - _to_int(r, "tgt") for r in steady)
            steady_txt = f"稳态偏差 F1={e1:+.1f} F2={e2:+.1f} F3={e3:+.1f} RPM"
        else:
            steady_txt = "无 READY 稳态段"
        dips = [
            max(0, _to_int(r, "tgt") - min(_to_int(r, "min1"), _to_int(r, "min2"), _to_int(r, "min3")))
            for r in rows
            if _to_int(r, "tgt") >= 500 and _to_int(r, "f_en") == 7
        ]
        max_dip = max(dips) if dips else 0
        iq_pk = max(max(_to_int(r, "iq1"), _to_int(r, "iq2"), _to_int(r, "iq3")) for r in rows)
        if "sat" in sample0:
            sat_ms = sum(_to_int(r, "sat") for r in rows)
        else:
            sat_ms = sum(_to_int(r, "sat1") + _to_int(r, "sat2") + _to_int(r, "sat3") for r in rows)
        lines.append(
            f"- 摩擦轮(3×M3508): {steady_txt} | 最大掉速 {max_dip} RPM | 峰值电流 {iq_pk} | 累计饱和 {sat_ms} ms"
        )

    if "fd_idx" in sample0:
        idx_vals = [_to_int(r, "fd_idx") for r in rows]
        idx_delta = max(0, idx_vals[-1] - idx_vals[0])
        epk = max(_to_int(r, "fd_epk") for r in rows)
        vpk = max(abs(_to_int(r, "fd_vpk" if "fd_vpk" in sample0 else "fd_vel")) for r in rows)
        ft_max = max(_to_int(r, "fd_t") for r in rows)
        lines.append(
            f"- 拨弹盘(DM4310):  索引增加 +{idx_delta} | 峰值出力 {epk}/1000 | |vel| 峰={vpk} mrad/s | 最高温={ft_max}℃"
        )

    return lines


def analyze_csv(path: Path) -> int:
    with path.open("r", encoding="utf-8") as f:
        rows: list[dict[str, object]] = list(csv.DictReader(f))
    header = f"=== 第二套蓝牙遥测分析: {path.name} ({len(rows)} 帧) ==="
    print(header)
    for line in _summarize_rows(rows):
        print(line)
    return 0


def _format_brief(mode: str, row: dict[str, int]) -> str:
    if mode == "pitch" or ("p_err" in row and "y_err" not in row):
        return (
            f"#{row['seq']} en={row['g_en']} p_ref={row['p_ref']} p_imu={row['p_imu']} "
            f"err={row['p_err']}(pk={row['p_epk']}) trq={row['p_trq']}(pk={row['p_tpk']}) "
            f"grav={row['p_grav']} {row['p_t']}C"
        )
    if mode == "yaw" or ("y_err" in row and "p_err" not in row):
        return (
            f"#{row['seq']} en={row['g_en']} y_ref={row['y_ref']} y_imu={row['y_imu']} "
            f"err={row['y_err']}(pk={row['y_epk']}) vcmd={row['y_vcmd']} base={row['y_base']} "
            f"trq={row['y_trq']} mode={row['y_mode']} fc=0x{row['y_fc']:02x}"
        )
    if mode == "fric":
        return (
            f"#{row['seq']} tgt={row['tgt']} rpm={row['r1']}/{row['r2']}/{row['r3']} "
            f"min={row['min1']}/{row['min2']}/{row['min3']} iq={row['iq1']}/{row['iq2']}/{row['iq3']} "
            f"sat={row['sat1']}/{row['sat2']}/{row['sat3']}"
        )
    if mode == "feeder":
        return (
            f"#{row['seq']} st={row['fd_st']} idx={row['fd_idx']} ang={row['fd_ang']} "
            f"vel={row['fd_vel']} epk={row['fd_epk']} max_dip={row['max_dip']} {row['fd_t']}C"
        )
    parts = [f"#{row['seq']}"]
    if "r1" in row:
        parts.append(f"F={row['r1']}/{row['r2']}/{row['r3']}(tgt={row['tgt']})")
    if "fd_idx" in row:
        parts.append(f"FD={row['fd_st']}/#{row['fd_idx']}/epk={row['fd_epk']}")
    if "p_err" in row:
        parts.append(f"P={row['p_imu']}({row['p_err']}mrad,{row['p_trq']}mNm)")
    if "y_err" in row:
        parts.append(f"Y={row['y_imu']}({row['y_err']}mrad,v={row['y_vcmd']})")
    return " ".join(parts)


def _connect_rfcomm(mac: str, channel: int, stop_flag: list[bool]) -> socket.socket | None:
    while not stop_flag[0]:
        s: socket.socket | None = None
        try:
            s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
            s.settimeout(6.0)
            s.connect((mac, channel))
            s.settimeout(0.05)
            return s
        except OSError as exc:
            if s is not None:
                try:
                    s.close()
                except OSError:
                    pass
            print(f"[BT2] 连接等待 ({exc})，1.5s 后重试...", flush=True)
            time.sleep(1.5)
    return None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mac", default=DEFAULT_MAC)
    parser.add_argument("--channel", type=int, default=DEFAULT_CHANNEL)
    parser.add_argument(
        "--mode",
        default="motor",
        choices=["hw", "motor", "gimbal", "pitch", "yaw", "fric", "feeder"],
    )
    parser.add_argument("--period", type=int, default=0, help="Override period in ms (0=firmware default)")
    parser.add_argument("--duration", type=float, default=0.0, help="Seconds (0=until Ctrl+C)")
    parser.add_argument("--print-hz", type=float, default=5.0, help="Console summary print rate")
    parser.add_argument("--raw", action="store_true", help="Print every received line")
    parser.add_argument("--keep-mode", action="store_true", help="Do not switch back to bt mode hw on exit")
    parser.add_argument("--analyze", type=Path, default=None, help="Offline summary of an existing CSV")
    args = parser.parse_args()

    if args.analyze is not None:
        return analyze_csv(args.analyze)

    stop_flag = [False]

    def handle_sig(_signum: int, _frame: object) -> None:
        stop_flag[0] = True

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    logs_dir = Path("logs")
    logs_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = logs_dir / f"bt_{args.mode}_{stamp}.csv"
    raw_path = logs_dir / f"bt_{args.mode}_{stamp}.log"
    latest_csv = logs_dir / "bt_latest.csv"

    sock = _connect_rfcomm(args.mac, args.channel, stop_flag)
    if sock is None:
        return 1

    print(f"[BT2] 已连接 {args.mac} (mode={args.mode}) -> {csv_path}", flush=True)
    try:
        sock.sendall(f"bt mode {args.mode}\r\n".encode("ascii"))
        if args.period > 0:
            time.sleep(0.08)
            sock.sendall(f"bt period {args.period}\r\n".encode("ascii"))
    except OSError as exc:
        print(f"[BT2] 发送模式命令失败: {exc}", flush=True)
        sock.close()
        return 1

    cols_map = {k: list(v) for k, v in DEFAULT_COLS.items()}
    pending_mt1: dict[int, dict[str, int]] = {}
    rows: list[dict[str, object]] = []
    csv_fields: list[str] = []
    csv_writer: csv.DictWriter[str] | None = None

    rx_buf = bytearray()
    t_start = time.monotonic()
    last_print = 0.0
    print_gap = (1.0 / args.print_hz) if args.print_hz > 0.0 else 0.0

    with csv_path.open("w", newline="", encoding="utf-8") as f_csv, raw_path.open("w", encoding="utf-8") as f_raw:
        while not stop_flag[0]:
            if args.duration > 0.0 and (time.monotonic() - t_start) >= args.duration:
                break
            try:
                chunk = sock.recv(4096)
                if not chunk:
                    print("[BT2] 蓝牙连接已断开", flush=True)
                    break
                rx_buf.extend(chunk)
            except socket.timeout:
                continue
            except OSError as exc:
                print(f"[BT2] 接收中断: {exc}", flush=True)
                break

            while b"\n" in rx_buf:
                raw_line, _, rest = rx_buf.partition(b"\n")
                rx_buf[:] = rest
                line = raw_line.decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                f_raw.write(line + "\n")
                if args.raw:
                    print(line, flush=True)

                if line.startswith("MTCOLS,"):
                    parts = line.split(",")
                    if len(parts) >= 3 and parts[1] in DATA_TAGS:
                        cols_map[parts[1]] = parts[2:]
                    continue

                if line.startswith(("MTHDR,", "MTPARAM_", "[OK]", "[ERR]", "[bt2]")):
                    if not args.raw:
                        print(line, flush=True)
                    continue

                if args.mode == "hw":
                    if not args.raw:
                        print(line, flush=True)
                    continue

                parsed = _parse_tag_row(line, cols_map)
                if parsed is None:
                    continue
                tag, data = parsed
                merged: dict[str, int] | None = None
                if args.mode == "motor":
                    if tag == "MT1":
                        pending_mt1[data["seq"]] = data
                        if len(pending_mt1) > 16:
                            oldest = min(pending_mt1.keys())
                            del pending_mt1[oldest]
                        continue
                    if tag == "MT2":
                        mt1 = pending_mt1.pop(data["seq"], None)
                        if mt1 is None:
                            continue
                        merged = dict(mt1)
                        for k, v in data.items():
                            if k not in merged:
                                merged[k] = v
                else:
                    merged = data

                if merged is None:
                    continue

                host_ts = f"{time.monotonic() - t_start:.3f}"
                out_row: dict[str, object] = {"host_ts": host_ts}
                out_row.update(merged)

                if csv_writer is None:
                    csv_fields = ["host_ts"] + list(merged.keys())
                    csv_writer = csv.DictWriter(f_csv, fieldnames=csv_fields)
                    csv_writer.writeheader()
                csv_writer.writerow(out_row)
                rows.append(out_row)

                now = time.monotonic()
                if not args.raw and print_gap > 0.0 and (now - last_print) >= print_gap:
                    last_print = now
                    print(_format_brief(args.mode, merged), flush=True)

        f_raw.flush()
        f_csv.flush()

    if not args.keep_mode and args.mode != "hw":
        try:
            sock.sendall(b"bt mode hw\r\n")
            time.sleep(0.08)
        except OSError:
            pass
    try:
        sock.close()
    except OSError:
        pass

    if rows:
        shutil.copy2(csv_path, latest_csv)
    print(f"\n[BT2] 结束 | 保存 {len(rows)} 帧 -> {csv_path}", flush=True)
    if args.mode != "hw":
        for line in _summarize_rows(rows):
            print(line)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
