#!/usr/bin/env python3
"""Single-socket Bluetooth exporter and 500 Hz analyzer for Yaw `yrec` captures."""
import argparse
import csv
import datetime
import math
import os
import socket
import time

DEFAULT_MAC = "20:26:41:ED:CC:57"
DEFAULT_CH = 1
OUT_DIR = os.path.join("logs", "gimbal_tune")
CSV_COLS = [
    "idx", "t_ms", "fb_age_ms", "imu_age_ms", "ht_fb_cnt", "ch0_milli",
    "y_ref_mrad", "y_imu_mrad", "y_mech_mrad", "y_wrate", "y_jvel",
    "y_vcmd", "y_vref", "flags", "ht_mode",
]


def _drain(sock, timeout=0.15):
    sock.settimeout(timeout)
    try:
        while sock.recv(4096):
            pass
    except OSError:
        pass


def _query_lines(sock, cmd, wait=0.8, stop_prefix=None):
    sock.sendall((cmd + "\r\n").encode("ascii"))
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
    return lines


def _apply_gtune_pairs(sock, pairs):
    chunk = []
    cur_len = 0
    for pair in pairs:
        add_len = len(pair) + (1 if chunk else 0)
        if chunk and (len(chunk) >= 4 or cur_len + add_len > 44):
            lines = _query_lines(sock, "gtune set " + " ".join(chunk), wait=1.5, stop_prefix="GTUNE_T,")
            if not any("[OK] GTUNE queued" in l for l in lines):
                raise RuntimeError(f"gtune set failed: {lines}")
            chunk = []
            cur_len = 0
            time.sleep(0.15)
        chunk.append(pair)
        cur_len += len(pair) + (1 if len(chunk) > 1 else 0)
    if chunk:
        lines = _query_lines(sock, "gtune set " + " ".join(chunk), wait=1.5, stop_prefix="GTUNE_T,")
        if not any("[OK] GTUNE queued" in l for l in lines):
            raise RuntimeError(f"gtune set failed: {lines}")
        time.sleep(0.15)


def _parse_kv(line):
    out = {}
    for tok in line.split(",")[1:]:
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


def _xcorr_lag_ms(x, y, dt_ms=2.0, min_lag=-20, max_lag=60):
    """Best positive lag k where x[i] correlates with y[i + k]."""
    n = len(x)
    if n < 20:
        return None, 0.0
    mx = sum(x) / n
    my = sum(y) / n
    xc = [v - mx for v in x]
    yc = [v - my for v in y]
    best_k = 0
    best_r = -2.0
    for k in range(min_lag, max_lag + 1):
        i0 = max(0, -k)
        i1 = min(n, n - k)
        if i1 - i0 < 20:
            continue
        num = sum(xc[i] * yc[i + k] for i in range(i0, i1))
        dx = sum(xc[i] * xc[i] for i in range(i0, i1))
        dy = sum(yc[i + k] * yc[i + k] for i in range(i0, i1))
        if dx <= 1e-6 or dy <= 1e-6:
            continue
        r = num / math.sqrt(dx * dy)
        if r > best_r:
            best_r = r
            best_k = k
    return best_k * dt_ms, best_r


def analyze_csv(path):
    header_info = {}
    rows = []
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line.startswith("# YREC_INFO,"):
                header_info = _parse_kv(line[2:])
            elif not line or line.startswith("#") or line.startswith("idx,"):
                continue
            else:
                parts = line.split(",")
                if len(parts) == len(CSV_COLS):
                    rows.append({c: int(v) for c, v in zip(CSV_COLS, parts)})
    if not rows:
        print(f"[ERR] No samples in {path}")
        return

    n = len(rows)
    trig = int(header_info.get("trig", 0))
    dts = [rows[i]["t_ms"] - rows[i - 1]["t_ms"] for i in range(1, n)]
    fb_ages = sorted(r["fb_age_ms"] for r in rows)
    imu_ages = sorted(r["imu_age_ms"] for r in rows)
    fb_gaps = [(rows[i]["idx"], rows[i]["t_ms"], rows[i]["ht_fb_cnt"] - rows[i - 1]["ht_fb_cnt"])
               for i in range(1, n) if rows[i]["ht_fb_cnt"] - rows[i - 1]["ht_fb_cnt"] != 1]
    sat_ticks = [r["t_ms"] for r in rows if r["flags"] & 2]
    flt_ticks = [r["t_ms"] for r in rows if r["flags"] & (8 | 16)]

    print(f"=== YREC 500 Hz 分析: {path} ({n} 帧, trig={trig}, trig_ms={header_info.get('trig_ms', '?')}) ===")
    if header_info:
        print(f"  参数: kp={int(header_info.get('kp_m', 0))/1000:.3f} slew={int(header_info.get('slew_m', 0))/1000:.1f} "
              f"bff={header_info.get('bff', '?')} rate={int(header_info.get('rate_m', 0))/1000:.2f} "
              f"acc={int(header_info.get('acc_m', 0))/1000:.1f} dec={int(header_info.get('dec_m', 0))/1000:.1f}")
    print(f"  总线/时序: dt={min(dts)}..{max(dts)} ms | fb_age={fb_ages[0]}/{fb_ages[n//2]}/{fb_ages[-1]} ms (min/med/max) "
          f"| imu_age={imu_ages[0]}/{imu_ages[n//2]}/{imu_ages[-1]} ms")
    print(f"  CAN2 反馈计数跳变(dCnt!=1): {len(fb_gaps)} 次 | sat(限幅/斜率限): {len(sat_ticks)} 拍 | 故障拍: {len(flt_ticks)}")
    if fb_gaps:
        d_zero = sum(1 for _, _, d in fb_gaps if d == 0)
        d_gt1 = sum(1 for _, _, d in fb_gaps if d > 1)
        print(f"    (dCnt==0 共 {d_zero} 拍[2ms内无新帧], dCnt>1 共 {d_gt1} 拍[单拍多帧])")

    dt_med = sorted(dts)[len(dts) // 2] if dts else 2
    lag_vj, r_vj = _xcorr_lag_ms([r["y_vcmd"] for r in rows], [r["y_jvel"] for r in rows], float(dt_med))
    lag_jw, r_jw = _xcorr_lag_ms([r["y_jvel"] for r in rows], [r["y_wrate"] for r in rows], float(dt_med))
    lag_vw, r_vw = _xcorr_lag_ms([r["y_vcmd"] for r in rows], [r["y_wrate"] for r in rows], float(dt_med))
    print(f"  2ms 互相关延迟: vcmd->jvel={lag_vj:+.0f}ms(r={r_vj:.3f}) | jvel->wrate={lag_jw:+.0f}ms(r={r_jw:.3f}) | vcmd->wrate={lag_vw:+.0f}ms(r={r_vw:.3f})")

    post = [r for r in rows if r["idx"] >= trig]
    if len(post) < 10:
        return
    # Wait until y_ref stops changing inside post window for pure release decay analysis.
    final_ref = post[-1]["y_ref_mrad"]
    hold_start = 0
    for i in range(len(post) - 1, -1, -1):
        if post[i]["y_ref_mrad"] != final_ref:
            hold_start = i + 1
            break
    hold = post[hold_start:]
    if len(hold) < 20:
        hold = post
    hold_ms = hold[-1]["t_ms"] - hold[0]["t_ms"]
    errs = [r["y_ref_mrad"] - r["y_imu_mrad"] for r in hold]
    ts = [r["t_ms"] for r in hold]
    imus = [r["y_imu_mrad"] for r in hold]
    mechs = [r["y_mech_mrad"] for r in hold]
    diffs = [r["y_imu_mrad"] - r["y_mech_mrad"] for r in hold]
    d0 = diffs[0]
    tw_pp = max(diffs) - min(diffs)
    imu_pp = max(imus) - min(imus)
    mech_pp = max(mechs) - min(mechs)

    # Zero crossings & half-cycle peaks
    zcs = []
    peaks = []
    s_idx = 0
    for k in range(1, len(errs)):
        if (errs[k - 1] > 0 and errs[k] <= 0) or (errs[k - 1] < 0 and errs[k] >= 0):
            if errs[k - 1] != errs[k]:
                zcs.append(ts[k - 1] + abs(errs[k - 1]) / abs(errs[k] - errs[k - 1]) * (ts[k] - ts[k - 1]))
            if k > s_idx:
                peaks.append(max(errs[s_idx:k], key=abs))
            s_idx = k
    if s_idx < len(errs):
        peaks.append(max(errs[s_idx:], key=abs))
    freq = 0.0
    if len(zcs) >= 2:
        hps = [zcs[k] - zcs[k - 1] for k in range(1, len(zcs))]
        freq = 500.0 / (sum(hps) / len(hps))
    d1 = abs(peaks[1]) / abs(peaks[0]) if len(peaks) >= 2 and abs(peaks[0]) > 0 else 0.0

    # Sustained >=300 ms inside +-5 mrad
    settle_ms = None
    min_sustained_ticks = max(1, int(round(300.0 / max(1, dt_med))))
    for k in range(len(errs) - min_sustained_ticks + 1):
        if all(abs(e) <= 5 for e in errs[k:]):
            settle_ms = ts[k] - ts[0]
            break

    # Quiet pre/post imu-mech comparison (|wrate|<20 and |jvel|<20 for >=50 ticks = 100 ms)
    def quiet_mean(slice_rows):
        q = [r["y_imu_mrad"] - r["y_mech_mrad"] for r in slice_rows
             if abs(r["y_wrate"]) < 20 and abs(r["y_jvel"]) < 20]
        return (sum(q) / len(q), len(q)) if len(q) >= 25 else (None, len(q))

    pre_q, pre_n = quiet_mean(rows[:max(1, trig)])
    post_q, post_n = quiet_mean(hold[-200:])
    print(f"  定参考保持段: t={ts[0]}..{ts[-1]} ({len(hold)} 拍, {hold_ms} ms) ref={final_ref} mrad")
    print(f"    imu_pp={imu_pp} | mech_pp={mech_pp} ({100*mech_pp/max(1,imu_pp):.0f}%) | (imu-mech)_pp={tw_pp} mrad")
    print(f"    f={freq:.2f} Hz | d1={d1:.2f} | peaks={peaks[:7]}")
    settle_s = f"{settle_ms} ms (持续>=300ms在±5mrad)" if settle_ms is not None else f"未完成 (末帧|err|={abs(errs[-1])} mrad)"
    print(f"    稳定时间: {settle_s}")
    if pre_q is not None and post_q is not None:
        print(f"    静止前后 imu-mech 偏移: pre={pre_q:.1f}(n={pre_n}) -> post={post_q:.1f}(n={post_n}), delta={post_q-pre_q:+.1f} mrad")
    else:
        print(f"    静止前后 imu-mech 偏移: 静止样本不足 (pre_n={pre_n}, post_n={post_n}; hold首尾差={diffs[-1]-d0:+d})")


def cmd_capture(args):
    os.makedirs(OUT_DIR, exist_ok=True)
    sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    sock.settimeout(8.0)
    sock.connect((args.mac, args.channel))
    try:
        time.sleep(0.2)
        _drain(sock, 0.2)
        if args.set:
            _apply_gtune_pairs(sock, args.set)
        if args.freeze:
            resp = _query_lines(sock, "yrec freeze", wait=1.0, stop_prefix="[OK] YREC")
            print("\n".join(resp))
        else:
            resp = _query_lines(sock, "yrec arm", wait=1.0, stop_prefix="[OK] YREC")
            print("\n".join(resp))
            print("已武装 yrec（500 Hz，触发后自动录满 1.28 s）：请在遥控器上推一下 Yaw 再干脆松手保持静止 1.5 s！")

        info = {}
        deadline = time.time() + args.timeout
        while time.time() < deadline:
            time.sleep(0.4)
            lines = _query_lines(sock, "yrec info", wait=0.8, stop_prefix="YREC_INFO,")
            hit = [l for l in lines if l.startswith("YREC_INFO,")]
            if hit:
                info = _parse_kv(hit[-1])
                st = int(info.get("state", -1))
                if st == 4:
                    print(f"已冻结! state=4 count={info.get('count')} trig={info.get('trig')} trig_ms={info.get('trig_ms')}")
                    break
        else:
            raise TimeoutError(f"等待 yrec 冻结超时 (last state={info.get('state', '?')})")

        count = int(info["count"])
        raw_rows = []
        start = 0
        t0 = time.time()
        while start < count:
            want = min(8, count - start)
            got = []
            for attempt in range(8):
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
                raise RuntimeError(f"yrec read {start} {want} failed after retries")
            raw_rows.extend(got)
            start += want
            if start % 96 == 0 or start == count:
                print(f"  导出进度: {start}/{count} ({time.time()-t0:.1f}s)")
    finally:
        sock.close()

    ts_tag = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    label = "".join(c if (c.isalnum() or c in "-_") else "_" for c in args.label)
    out_path = os.path.join(OUT_DIR, f"{ts_tag}_yrec_{label}.csv")
    with open(out_path, "w", encoding="utf-8", newline="") as f:
        info_str = ",".join(f"{k}={v}" for k, v in info.items())
        f.write(f"# YREC_INFO,{info_str}\n")
        w = csv.writer(f)
        w.writerow(CSV_COLS)
        for line in raw_rows:
            w.writerow(line.split(",")[1:])
    print(f"已保存 {len(raw_rows)} 帧到 {out_path}")
    analyze_csv(out_path)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--mac", default=DEFAULT_MAC)
    p.add_argument("--channel", type=int, default=DEFAULT_CH)
    sub = p.add_subparsers(dest="cmd", required=True)
    cap = sub.add_parser("capture")
    cap.add_argument("--label", default="release")
    cap.add_argument("--timeout", type=float, default=25.0)
    cap.add_argument("--freeze", action="store_true")
    cap.add_argument("--set", nargs="+", default=None)
    ana = sub.add_parser("analyze")
    ana.add_argument("csv")
    args = p.parse_args()
    if args.cmd == "capture":
        cmd_capture(args)
    else:
        analyze_csv(args.csv)


if __name__ == "__main__":
    main()
