#!/usr/bin/env python3
"""Single-socket automated +/-30 deg 500 Hz Yaw tuning sweep using ytrial + yrec."""
import argparse
import csv
import datetime
import math
import os
from pathlib import Path
import socket
import time

if __package__:
    from . import yaw_step_metrics as step
else:
    import yaw_step_metrics as step

DEFAULT_MAC = "20:26:41:ED:CC:57"
DEFAULT_CH = 1
OUT_DIR = os.path.join("logs", "gimbal_tune")
CSV_COLS = list(step.FIELDS)


def _drain(sock, timeout=0.15):
    sock.settimeout(timeout)
    try:
        while sock.recv(4096):
            pass
    except OSError:
        pass


def _send_paced(sock, cmd):
    data = (cmd + "\r\n").encode("ascii")
    for b in data:
        sock.sendall(bytes((b,)))
        time.sleep(0.002)


def _query_lines(sock, cmd, wait=1.5, stop_prefix=None, retries=2):
    for attempt in range(retries + 1):
        _drain(sock, 0.08)
        _send_paced(sock, cmd)
        buf = ""
        lines = []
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
                line, buf = buf.split("\n", 1)
                line = line.strip()
                if line:
                    lines.append(line)
                    if stop_prefix and line.startswith(stop_prefix):
                        return lines
        if lines and (not stop_prefix or any(l.startswith(stop_prefix) for l in lines)):
            return lines
        if attempt < retries:
            time.sleep(0.25)
    return lines


def _parse_kv(line):
    out = {}
    for tok in line.split(",")[1:]:
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


def _apply_pairs(sock, pairs):
    chunk = []
    cur_len = 0
    for pair in pairs:
        add_len = len(pair) + (1 if chunk else 0)
        if chunk and (len(chunk) >= 2 or cur_len + add_len > 28):
            lines = _query_lines(sock, "gtune set " + " ".join(chunk), wait=2.0, stop_prefix="GTUNE_T,", retries=3)
            if not any("[OK] GTUNE queued" in l for l in lines):
                raise RuntimeError(f"gtune set failed: {lines}")
            chunk, cur_len = [], 0
            time.sleep(0.25)
        chunk.append(pair)
        cur_len += len(pair) + (1 if len(chunk) > 1 else 0)
    if chunk:
        lines = _query_lines(sock, "gtune set " + " ".join(chunk), wait=2.0, stop_prefix="GTUNE_T,", retries=3)
        if not any("[OK] GTUNE queued" in l for l in lines):
            raise RuntimeError(f"gtune set failed: {lines}")
        time.sleep(0.30)


def _export_yrec(sock, info):
    count = int(info["count"])
    raw_rows = []
    start = 0
    while start < count:
        want = min(8, count - start)
        got = []
        for _ in range(10):
            lines = _query_lines(sock, f"yrec read {start} {want}", wait=1.2, stop_prefix="YREC_END,")
            if any("[BUSY]" in l for l in lines):
                time.sleep(0.15)
                continue
            chunk_rows = [l for l in lines if l.startswith("YREC,")]
            end_line = [l for l in lines if l.startswith("YREC_END,")]
            if end_line and len(chunk_rows) == want and end_line[-1].endswith(",1"):
                got = chunk_rows
                break
            time.sleep(0.15)
        if not got:
            raise RuntimeError(f"yrec read {start} {want} failed")
        raw_rows.extend(got)
        start += want
    return raw_rows


def _metrics(path, ch0, move_ms):
    m = step.analyze(path)
    if not m["valid"] or m["tail_rms_mrad"] is None:
        issues = {k: m[k] for k in ("fault_ticks", "fb_gaps", "dt_errors", "bad_mode_ticks", "tail_rms_mrad")}
        raise RuntimeError(f"invalid capture {path}: {issues}")
    # Only the visible portion of a long command fits in the pre-trigger ring.
    rows, trig = step._read(Path(path))
    visible = (m["trigger_ms"] - m["start_ms"]) & step.MASK
    expected = min(move_ms, trig * step.PERIOD)
    if m["ch0_milli"] != ch0 or abs(visible - expected) >= step.PERIOD:
        raise RuntimeError(f"unexpected pulse in {path}: ch0={m['ch0_milli']}, visible={visible}ms")
    rows = rows[m["discarded_rows"]:]

    active = [r for r in rows if abs(r["ch0_milli"]) >= 120]
    act_rms = math.sqrt(sum((r["y_ref_mrad"] - r["y_imu_mrad"]) ** 2 for r in active) / max(1, len(active)))

    post = [r for r in rows if r["idx"] >= trig]
    final_ref = post[-1]["y_ref_mrad"]
    hold_start = 0
    for i in range(len(post) - 1, -1, -1):
        if post[i]["y_ref_mrad"] != final_ref:
            hold_start = i + 1
            break
    hold = post[hold_start:]
    errs = [r["y_ref_mrad"] - r["y_imu_mrad"] for r in hold]
    ts = [r["t_ms"] for r in hold]
    peak = max((abs(e) for e in errs), default=0)
    sig_zc = 0
    sign_state = 0
    for e in errs:
        if e >= 3:
            if sign_state == -1:
                sig_zc += 1
            sign_state = 1
        elif e <= -3:
            if sign_state == 1:
                sig_zc += 1
            sign_state = -1
    peaks = []
    s_idx = 0
    for k in range(1, len(errs)):
        if (errs[k - 1] > 0 and errs[k] <= 0) or (errs[k - 1] < 0 and errs[k] >= 0):
            if k > s_idx:
                peaks.append(abs(max(errs[s_idx:k], key=abs)))
            s_idx = k
    if s_idx < len(errs):
        peaks.append(abs(max(errs[s_idx:], key=abs)))
    d1 = (peaks[1] / peaks[0]) if len(peaks) >= 2 and peaks[0] > 0 else 0.0
    s300_5 = None
    # Include both endpoints. 150 samples only span 298 ms.
    width = step.WINDOW // step.PERIOD + 1
    for k in range(len(errs) - width + 1):
        if all(abs(e) <= 5 for e in errs[k:k + width]):
            s300_5 = (ts[k] - ts[0]) & step.MASK
            break
    imus = [r["y_imu_mrad"] for r in rows]
    m.update(max_abs_error_mrad=peak, s300_5=s300_5, sig_zc=sig_zc, d1=d1, act_rms=act_rms,
             travel_mrad=max(imus) - min(imus), peaks=peaks[:6])
    return m


def _score(m):
    # Preserve the existing weights and maximum absolute hold error penalty.
    st = m["settle_ms"] if m["settle_ms"] is not None else 1800.0 + abs(m["end_error_mrad"]) * 20.0
    return (st + 8.0 * m["max_abs_error_mrad"] + 60.0 * m["sig_zc"]
            + 5.0 * m["act_rms"] + 30.0 * m["tail_rms_mrad"])


def _summary(m):
    clipped = "(起点截断)" if m["start_clipped"] else ""
    settled = f"{m['settle_ms']}ms" if m["settle_ms"] is not None else "未确认"
    return (f"参考行程={m['delta_ref_mrad']:+d}mrad{clipped} | 有向过冲={m['overshoot_mrad']}mrad"
            f"({m['overshoot_pct']:.1f}%) | 跨线反摆={m['rebound_mrad']}mrad | "
            f"停后最大退回={m['max_retreat_mrad']}mrad | 欠位={m['lag_mrad']}mrad | "
            f"最大绝对误差={m['max_abs_error_mrad']}mrad | 严格调节时间={settled} | "
            f"tailRMS={m['tail_rms_mrad']:.2f}mrad | 峰速={m['peak_jvel_mrad_s']}mrad/s")


def _write_report(path, results):
    with open(path, "x", encoding="utf-8", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=["name", "params", "score", *results[0][3]])
        writer.writeheader()
        for score, name, pairs, metrics in results:
            writer.writerow(dict(name=name, params=" ".join(pairs), score=score, **metrics))


def _trial_command(sock, action, args=""):
    # A lost ACK does not mean the board failed to execute a motion.
    cmd = f"ytrial {action}{args}"
    lines = _query_lines(sock, cmd, wait=2.0, stop_prefix="[OK]", retries=0)
    if not any(l.startswith(f"[OK] YTRIAL {action} queued") for l in lines):
        raise RuntimeError(f"{cmd} not acknowledged, stopped without retry: {lines}")


def _rec_info(sock):
    lines = _query_lines(sock, "yrec info", wait=0.8, stop_prefix="YREC_INFO,")
    for line in lines:
        if line.startswith("YREC_INFO,"):
            return _parse_kv(line)
    raise RuntimeError(f"missing YREC_INFO: {lines}")


def _capture(sock, name, ch0, move_ms):
    prev = _rec_info(sock)
    if int(prev["state"]) not in (0, 4):
        raise RuntimeError(f"[{name}] recorder busy: {prev}")
    expected_seq = (int(prev["seq"]) + 1) & step.MASK
    _trial_command(sock, "pulse", f" {ch0} {move_ms}")
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        time.sleep(0.35)
        lines = _query_lines(sock, "ytrial status", wait=0.6, stop_prefix="YTRIAL,")
        status = next((_parse_kv(l) for l in lines if l.startswith("YTRIAL,")), None)
        if status is None:
            continue
        if int(status["abort"]):
            _apply_pairs(sock, SAFE_ROLLBACK)
            raise RuntimeError(f"[{name}] ytrial aborted: {status} -> rolled back to safe params")
        if int(status["state"]) != 0:
            continue
        info = _rec_info(sock)
        if int(info["state"]) == 4:
            if int(info["seq"]) != expected_seq:
                raise RuntimeError(f"[{name}] expected YREC seq={expected_seq}, got {info['seq']}")
            rows = _export_yrec(sock, info)
            if _rec_info(sock) != info:
                raise RuntimeError(f"[{name}] recording changed during export")
            return info, rows
    _apply_pairs(sock, SAFE_ROLLBACK)
    raise TimeoutError(f"[{name}] yrec freeze timeout")


def _wait_center(sock, label):
    _trial_command(sock, "center")
    deadline = time.time() + 4.5
    while time.time() < deadline:
        time.sleep(0.25)
        lines = _query_lines(sock, "ytrial status", wait=0.6, stop_prefix="YTRIAL,")
        hit = [l for l in lines if l.startswith("YTRIAL,")]
        if hit:
            kv = _parse_kv(hit[-1])
            st = int(kv.get("state", -1))
            ab = int(kv.get("abort", 0))
            if st == 0:
                if ab != 0:
                    raise RuntimeError(f"[{label}] ytrial center aborted: abort={ab}")
                time.sleep(0.7)
                return
    raise TimeoutError(f"[{label}] ytrial center timeout")


SAFE_ROLLBACK = [
    "y_kp=4.2", "y_slew=35", "y_bff=0", "y_nf=2.55",
    "y_nzn=0.25", "y_nzd=0.95", "y_aff=0.05",
    "y_rtau=0", "y_ki=0",
    "y_rate=2.2", "y_acc=10", "y_dec=16",
]


def _build_trials(suite):
    if suite == "gentle":
        return [
            ("t0_base_kp48", ["y_kp=4.8", "y_slew=35", "y_bff=0", "y_nf=0", "y_aff=0", "y_rtau=0", "y_ki=0"]),
            ("t1_notch_kp48", ["y_kp=4.8", "y_slew=40", "y_bff=0", "y_nf=2.55", "y_nzn=0.25", "y_nzd=0.95", "y_aff=0", "y_rtau=0", "y_ki=0"]),
            ("t2_notch_aff_kp55", ["y_kp=5.5", "y_slew=45", "y_bff=0", "y_nf=2.55", "y_nzn=0.25", "y_nzd=1.00", "y_aff=0.07", "y_rtau=0", "y_ki=0"]),
            ("t3_notch_aff_kp65", ["y_kp=6.5", "y_slew=50", "y_bff=0", "y_nf=2.55", "y_nzn=0.25", "y_nzd=1.05", "y_aff=0.08", "y_rtau=0", "y_ki=0"]),
            ("t4_gentle_kp42", ["y_kp=4.2", "y_slew=35", "y_bff=0", "y_nf=2.55", "y_nzn=0.25", "y_nzd=0.95", "y_aff=0.05", "y_rtau=0", "y_ki=0"]),
        ]
    if suite == "2dof":
        return [
            ("d0_f1_ref", ["y_rate=3.8", "y_acc=20", "y_dec=32", "expo=0.35", "y_kp=4.5", "y_slew=65", "y_bff=0", "y_nf=2.55", "y_nzn=0.25", "y_nzd=0.95", "y_aff=0.05", "y_rtau=0", "y_ki=0"]),
            ("d1_rt60_kp55_a03", ["y_rate=3.8", "y_acc=22", "y_dec=32", "expo=0.35", "y_kp=5.5", "y_slew=80", "y_bff=0", "y_nf=2.45", "y_nzn=0.26", "y_nzd=0.88", "y_aff=0.03", "y_rtau=0.060", "y_ki=0"]),
            ("d2_rt60_kp65_a045", ["y_rate=3.8", "y_acc=22", "y_dec=32", "expo=0.35", "y_kp=6.5", "y_slew=85", "y_bff=0", "y_nf=2.45", "y_nzn=0.26", "y_nzd=0.95", "y_aff=0.045", "y_rtau=0.060", "y_ki=0"]),
            ("d3_rt60_kp65_ki6", ["y_rate=3.8", "y_acc=22", "y_dec=32", "expo=0.35", "y_kp=6.5", "y_slew=85", "y_bff=0", "y_nf=2.45", "y_nzn=0.26", "y_nzd=0.95", "y_aff=0.045", "y_rtau=0.060", "y_ki=6"]),
            ("d4_rt75_kp70_ki6", ["y_rate=4.0", "y_acc=24", "y_dec=34", "expo=0.35", "y_kp=7.0", "y_slew=90", "y_bff=0", "y_nf=2.45", "y_nzn=0.26", "y_nzd=1.00", "y_aff=0.05", "y_rtau=0.075", "y_ki=6"]),
            ("d5_rt50_kp60_f255", ["y_rate=4.0", "y_acc=24", "y_dec=34", "expo=0.35", "y_kp=6.0", "y_slew=85", "y_bff=0", "y_nf=2.55", "y_nzn=0.25", "y_nzd=0.90", "y_aff=0.04", "y_rtau=0.050", "y_ki=5"]),
            ("d6_rt65_kp80_ki8", ["y_rate=4.0", "y_acc=24", "y_dec=36", "expo=0.35", "y_kp=8.0", "y_slew=95", "y_bff=0", "y_nf=2.45", "y_nzn=0.26", "y_nzd=1.00", "y_aff=0.05", "y_rtau=0.065", "y_ki=8"]),
        ]
    return [
        ("f0_fast_base", ["y_rate=3.8", "y_acc=20", "y_dec=32", "expo=0.35", "y_kp=4.8", "y_slew=65", "y_bff=0", "y_nf=0", "y_aff=0"]),
        ("f1_kp45_a05", ["y_rate=3.8", "y_acc=20", "y_dec=32", "expo=0.35", "y_kp=4.5", "y_slew=65", "y_bff=0", "y_nf=2.55", "y_nzn=0.25", "y_nzd=0.95", "y_aff=0.05"]),
        ("f2_kp52_a06", ["y_rate=3.8", "y_acc=20", "y_dec=32", "expo=0.35", "y_kp=5.2", "y_slew=75", "y_bff=0", "y_nf=2.55", "y_nzn=0.25", "y_nzd=1.00", "y_aff=0.06"]),
        ("f3_kp60_a065", ["y_rate=4.0", "y_acc=24", "y_dec=36", "expo=0.35", "y_kp=6.0", "y_slew=85", "y_bff=0", "y_nf=2.55", "y_nzn=0.25", "y_nzd=1.05", "y_aff=0.065"]),
        ("f4_kp55_f240", ["y_rate=4.0", "y_acc=24", "y_dec=36", "expo=0.35", "y_kp=5.5", "y_slew=80", "y_bff=0", "y_nf=2.40", "y_nzn=0.25", "y_nzd=1.00", "y_aff=0.06"]),
        ("f5_kp55_a045", ["y_rate=4.0", "y_acc=24", "y_dec=36", "expo=0.35", "y_kp=5.5", "y_slew=80", "y_bff=0", "y_nf=2.55", "y_nzn=0.25", "y_nzd=0.95", "y_aff=0.045"]),
    ]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--mac", default=DEFAULT_MAC)
    p.add_argument("--channel", type=int, default=DEFAULT_CH)
    p.add_argument("--suite", choices=["gentle", "fast", "2dof"], default="gentle")
    p.add_argument("--ch0", type=int, default=400)
    p.add_argument("--move-ms", type=int, default=220)
    p.add_argument("--alternate", action="store_true")
    args = p.parse_args()
    if not 150 <= abs(args.ch0) <= 650 or not 60 <= args.move_ms <= 600:
        p.error("require |ch0| in 150..650 and move-ms in 60..600")

    os.makedirs(OUT_DIR, exist_ok=True)
    trials = _build_trials(args.suite)

    sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    sock.settimeout(8.0)
    sock.connect((args.mac, args.channel))
    results = []
    try:
        time.sleep(0.25)
        _drain(sock, 0.2)
        _query_lines(sock, "stream off", wait=0.6, stop_prefix="[OK]")
        time.sleep(0.2)
        _drain(sock, 0.2)
        gl = _query_lines(sock, "gimbal status", wait=1.2, stop_prefix="GIMBAL_PORT,")
        if not any("en=0x3" in l and "fault=0x0" in l for l in gl):
            raise RuntimeError(f"Gimbal not armed/healthy: {gl}")
        _trial_command(sock, "anchor")
        time.sleep(0.2)
        alt_tag = "交替±方向" if args.alternate else "单向"
        print(f"已设定 ±30° 安全锚点，准备执行 [{args.suite}] {len(trials)} 组 500 Hz 自动脉冲扫参 (|ch0|={abs(args.ch0)}, ms={args.move_ms}, {alt_tag})...")

        for idx, (name, pairs) in enumerate(trials):
            ch0 = (-abs(args.ch0) if (args.alternate and idx % 2 == 1) else abs(args.ch0))
            if args.ch0 < 0 and not args.alternate:
                ch0 = args.ch0
            print(f"\n--- {name} (ch0={ch0:+d}, ms={args.move_ms}): {' '.join(pairs)} ---")
            _apply_pairs(sock, pairs)
            params = _query_lines(sock, "gtune show", stop_prefix="GTUNE_T,")
            params = [line for line in params if line.startswith(("GTUNE_P,", "GTUNE_Y,", "GTUNE_T,"))]
            if [line.split(",", 1)[0] for line in params] != ["GTUNE_P", "GTUNE_Y", "GTUNE_T"]:
                raise RuntimeError(f"[{name}] missing tuning readback, stopped before pulse")
            info, raw_rows = _capture(sock, name, ch0, args.move_ms)
            ts_tag = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            out_path = os.path.join(OUT_DIR, f"{ts_tag}_auto_{name}.csv")
            with open(out_path, "x", encoding="utf-8", newline="") as f:
                f.write("# YREC_INFO," + ",".join(f"{k}={v}" for k, v in info.items()) + "\n")
                for line in params:
                    f.write(f"# {line}\n")
                f.write(f"# PULSE,ch0={ch0},duration_ms={args.move_ms}\n")
                w = csv.writer(f)
                w.writerow(CSV_COLS)
                for l in raw_rows:
                    w.writerow(l.split(",")[1:])
            m = _metrics(out_path, ch0, args.move_ms)
            sc = _score(m)
            results.append((sc, name, pairs, m))
            print(f"  {_summary(m)} | score={sc:.1f}")
            print(f"  IMU行程={m['travel_mrad']}mrad | s300_5={m['s300_5']} | "
                  f"sigZC={m['sig_zc']} | d1={m['d1']:.2f} | actRMS={m['act_rms']:.1f} | "
                  f"tailPP={m['tail_pp_mrad']} | tw_pp={m['twist_pp_mrad']} | sat={m['sat_ticks']} | "
                  f"剔除旧帧={m['discarded_rows']} | peaks={m['peaks']} | {out_path}")
            _wait_center(sock, name)

        results.sort(key=lambda x: x[0])
        report = os.path.join(OUT_DIR, f"{ts_tag}_yaw_report_{args.suite}.csv")
        _write_report(report, results)
        print(f"\n=== 自动调参对比总表 (按综合得分排序) {report} ===")
        for sc, name, pairs, m in results:
            print(f"  {name:20s} | {_summary(m)} | score={sc:.1f}")
        _, best_name, best_pairs, _ = results[0]
        print(f"\n最优配置: {best_name} -> {' '.join(best_pairs)}")
        _apply_pairs(sock, best_pairs)
        print("已将最优配置热写入 RAM，云台已安全回到锚点！")
    finally:
        try:
            _query_lines(sock, "stream on", wait=0.4, stop_prefix="[OK]")
        except OSError:
            pass
        sock.close()


if __name__ == "__main__":
    main()
