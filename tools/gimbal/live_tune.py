#!/usr/bin/env python3
"""Live Bluetooth gimbal tuning, gravity fitting, and agility/auto-aim analyzer (stdlib only)."""

from __future__ import annotations

import argparse
import codecs
import csv
import math
import socket
import statistics
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

DEFAULT_MAC = "20:26:41:ED:CC:57"
DEFAULT_CHANNEL = 1
LOG_DIR = Path("logs/gimbal_tune")

DEFAULT_COLS: dict[str, list[str]] = {
    "MT2": "seq,t_ms,win,ch0,ch1,g_en,g_run,g_flt,imu_ok,p_ref,p_imu,p_err,p_epk,p_mech,p_rate,p_rpk,p_trq,p_tpk,p_grav,p_t,y_ref,y_imu,y_err,y_epk,y_mech,y_wrate,y_jvel,y_base,y_vcmd,y_vpk,y_trq,y_tpk,y_mode,y_fc".split(","),
    "MTP": "seq,t_ms,win,ch1,g_en,g_flt,p_ref,p_imu,p_err,p_epk,p_mech,p_rate,p_rpk,p_trq,p_tpk,p_grav,p_t".split(","),
    "MTY": "seq,t_ms,win,ch0,g_en,g_flt,y_ref,y_imu,y_err,y_epk,y_mech,y_wrate,y_jvel,y_base,y_vcmd,y_vpk,y_trq,y_tpk,y_mode,y_fc".split(","),
}


def _check_bt_free(mac: str) -> None:
    try:
        out = subprocess.check_output(["ps", "aux"], text=True, stderr=subprocess.DEVNULL)
    except Exception:
        return
    mac_l = mac.lower()
    for line in out.splitlines():
        ll = line.lower()
        if "live_tune.py" in ll or "grep" in ll:
            continue
        if mac_l in ll or "bt_motor_monitor" in ll:
            raise RuntimeError(f"蓝牙可能被占用: {line.strip()}")


def _connect(mac: str, channel: int) -> socket.socket:
    _check_bt_free(mac)
    s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    s.settimeout(5.0)
    s.connect((mac, channel))
    s.settimeout(0.35)
    return s


def _drain(sock: socket.socket, dec: codecs.IncrementalDecoder, duration_s: float) -> str:
    end = time.time() + duration_s
    chunks: list[str] = []
    while time.time() < end:
        try:
            data = sock.recv(4096)
            if not data:
                break
            chunks.append(dec.decode(data))
        except socket.timeout:
            pass
    return "".join(chunks)


def _send_and_read(sock: socket.socket, dec: codecs.IncrementalDecoder, cmd: str, wait_s: float = 0.6) -> list[str]:
    sock.sendall((cmd.strip() + "\r\n").encode("utf-8"))
    raw = _drain(sock, dec, wait_s)
    return [ln.strip() for ln in raw.replace("\r", "\n").splitlines() if ln.strip()]


def _parse_kv(line: str, prefix: str) -> dict[str, int] | None:
    if not line.startswith(prefix + ","):
        return None
    out: dict[str, int] = {}
    for part in line.split(",")[1:]:
        if "=" not in part:
            continue
        k, v = part.split("=", 1)
        try:
            out[k] = int(v)
        except ValueError:
            pass
    return out


def _format_gtune(lines: list[str]) -> str:
    gp = gy = gt = None
    for ln in lines:
        if ln.startswith("GTUNE_P,"):
            gp = _parse_kv(ln, "GTUNE_P")
        elif ln.startswith("GTUNE_Y,"):
            gy = _parse_kv(ln, "GTUNE_Y")
        elif ln.startswith("GTUNE_T,"):
            gt = _parse_kv(ln, "GTUNE_T")
    if not gp and not gy and not gt:
        return "\n".join(lines)

    out: list[str] = []
    if gp:
        out.append(
            f"[GTUNE Pitch rev={gp.get('rev', 0)}] "
            f"kp={gp['kp_m']/1000:.3f} Nm/rad | kv={gp['kv_m']/1000:.3f} Nm·s/rad | "
            f"ki={gp['ki_m']/1000:.3f} | gcos={gp['gcos_m']/1000:.3f} Nm | gsin={gp['gsin_m']/1000:.3f} Nm"
        )
        out.append(
            f"  eso={gp['eso_m']/1000:.3f} (bw={gp['esobw_m']/1000:.1f} rad/s, cslew={gp['cslew_m']/1000:.1f}) | "
            f"J={gp['j_u']/1e6:.4f} | b={gp['b_m']/1000:.3f} | coul={gp['coul_m']/1000:.3f} | "
            f"slew={gp['slew_m']/1000:.1f} | vtau={gp['vtau_ms']} ms | aff={gp['aff']}"
        )
    if gy:
        out.append(
            f"[GTUNE Yaw]   "
            f"kp={gy['kp_m']/1000:.3f} s^-1 | slew={gy['slew_m']/1000:.1f} rad/s^2 | "
            f"btau={gy['btau_ms']} ms | bff={gy['bff']}"
        )
    if gt:
        out.append(
            f"[GTUNE Stick] "
            f"P rate={gt['p_rate_m']/1000:.2f} acc={gt['p_acc_m']/1000:.1f} dec={gt['p_dec_m']/1000:.1f} | "
            f"Y rate={gt['y_rate_m']/1000:.2f} acc={gt['y_acc_m']/1000:.1f} dec={gt['y_dec_m']/1000:.1f} | "
            f"db={gt['db_m']/1000:.3f} expo={gt['expo_m']/1000:.2f}"
        )
    return "\n".join(out)


def _load_csv(path: Path) -> tuple[list[dict[str, int]], list[str]]:
    meta: list[str] = []
    rows: list[dict[str, int]] = []
    with path.open("r", encoding="utf-8") as f:
        header_lines: list[str] = []
        data_lines: list[str] = []
        for ln in f:
            s = ln.strip()
            if not s:
                continue
            if s.startswith("#"):
                meta.append(s)
            else:
                data_lines.append(s)
        if not data_lines:
            return rows, meta
        reader = csv.DictReader(data_lines)
        for r in reader:
            parsed: dict[str, int] = {}
            for k, v in r.items():
                if k is None or v is None or v == "":
                    continue
                try:
                    parsed[k] = int(v)
                except ValueError:
                    pass
            if parsed:
                rows.append(parsed)
    return rows, meta


def _rms(vals: list[float]) -> float:
    return math.sqrt(sum(v * v for v in vals) / len(vals)) if vals else 0.0


def _solve_2x2(a11: float, a12: float, a22: float, b1: float, b2: float) -> tuple[float, float] | None:
    det = a11 * a22 - a12 * a12
    if abs(det) < 1e-6:
        return None
    x1 = (b1 * a22 - b2 * a12) / det
    x2 = (a11 * b2 - a12 * b1) / det
    return x1, x2


def fit_gravity_rows(rows: list[dict[str, int]], angle_col: str = "p_mech") -> int:
    if not rows or "p_trq" not in rows[0]:
        print("错误: CSV 缺少 p_trq 列（请用 --mode pitch 或 --mode gimbal 采集）")
        return 1
    col = angle_col if angle_col in rows[0] else "p_imu"
    if col not in rows[0]:
        print(f"错误: CSV 缺少 {angle_col}/p_imu 列（请用 --mode pitch 或 --mode gimbal 采集）")
        return 1

    # Detect stationary plateaus: |p_rate| <= 30 mrad/s and |ch1| <= 40 for >= 0.4 s
    plateaus: list[list[dict[str, int]]] = []
    cur: list[dict[str, int]] = []
    for r in rows:
        en_p = (r.get("g_en", 0) & 2) != 0
        rate = abs(r.get("p_rate", 0))
        ch1 = abs(r.get("ch1", 0))
        if en_p and rate <= 30 and ch1 <= 40:
            if cur:
                # Split plateau if angle moved more than 35 mrad (~2 deg) from plateau start
                if abs(r[col] - cur[0][col]) > 35:
                    if (cur[-1]["t_ms"] - cur[0]["t_ms"]) >= 400:
                        plateaus.append(cur)
                    cur = [r]
                else:
                    cur.append(r)
            else:
                cur = [r]
        else:
            if cur and (cur[-1]["t_ms"] - cur[0]["t_ms"]) >= 400:
                plateaus.append(cur)
            cur = []
    if cur and (cur[-1]["t_ms"] - cur[0]["t_ms"]) >= 400:
        plateaus.append(cur)

    if len(plateaus) < 2:
        print(f"只检测到 {len(plateaus)} 个静止平台（需要至少 2 个不同仰角，建议 4~5 个点从低到高各停稳 1.5 s）。")
        return 1

    print(f"检测到 {len(plateaus)} 个 Pitch 静止平台（拟合角列: {col}）:")
    pts: list[tuple[float, float]] = []
    a11 = a12 = a22 = b1 = b2 = 0.0
    for idx, pl in enumerate(plateaus, 1):
        # Trim edges by 15% to avoid residual settling
        trim = len(pl) // 7
        mid = pl[trim:len(pl) - trim] if len(pl) > 2 * trim + 2 else pl
        ang_rad = statistics.mean(r[col] / 1000.0 for r in mid)
        mech_rad = statistics.mean(r.get("p_mech", r[col]) / 1000.0 for r in mid)
        imu_rad = statistics.mean(r.get("p_imu", r[col]) / 1000.0 for r in mid)
        trq_nm = statistics.mean(r["p_trq"] / 1000.0 for r in mid)
        grav_mnm = statistics.mean(r.get("p_grav", 0) for r in mid)
        err_mrad = statistics.mean(r.get("p_err", 0) for r in mid)
        print(
            f"  #{idx}: n={len(mid):3d} | p_mech={math.degrees(mech_rad):+6.1f}° | p_imu={math.degrees(imu_rad):+6.1f}° | "
            f"p_trq={trq_nm*1000:+6.0f} mNm | old_grav={grav_mnm:+6.0f} mNm | err={err_mrad:+5.1f} mrad"
        )
        c, s = math.cos(ang_rad), math.sin(ang_rad)
        a11 += c * c
        a12 += c * s
        a22 += s * s
        b1 += c * trq_nm
        b2 += s * trq_nm
        pts.append((ang_rad, trq_nm))

    # Also check angular span
    angs = [math.degrees(p[0]) for p in pts]
    span_deg = max(angs) - min(angs)
    sol = _solve_2x2(a11, a12, a22, b1, b2)
    if sol is None or span_deg < 10.0:
        print(f"仰角跨度不足 ({span_deg:.1f}°) 或矩阵奇异，无法可靠拟合 G_cos/G_sin。")
        return 1

    gcos, gsin = sol
    res_mnm = [(trq - (gcos * math.cos(ang) + gsin * math.sin(ang))) * 1000.0 for ang, trq in pts]
    print(f"\n拟合结果（跨度 {span_deg:.1f}°）:")
    print(f"  G_cos = {gcos:+.4f} Nm | G_sin = {gsin:+.4f} Nm")
    print(f"  残差 RMS = {_rms(res_mnm):.1f} mNm | 最大残差 = {max(abs(x) for x in res_mnm):.1f} mNm")
    if -3.0 <= gcos <= 3.0 and -3.0 <= gsin <= 3.0:
        print(f"  建议命令: gtune set p_gcos={gcos:.3f} p_gsin={gsin:.3f}")
    else:
        print("  警告: 拟合值超出 [-3.0, +3.0] Nm 安全范围，请检查数据是否有外力/碰限位。")
    return 0


def _analyze_axis(rows: list[dict[str, int]], axis: str) -> None:
    if axis == "pitch":
        en_bit, ch_k, ref_k, err_k, epk_k, rate_k, rpk_k, act_k, apk_k = (
            2, "ch1", "p_ref", "p_err", "p_epk", "p_rate", "p_rpk", "p_trq", "p_tpk"
        )
        label, act_name, act_unit = "Pitch (DM4310)", "trq", "mNm"
    else:
        en_bit, ch_k, ref_k, err_k, epk_k, rate_k, rpk_k, act_k, apk_k = (
            1, "ch0", "y_ref", "y_err", "y_epk", "y_wrate", "y_vpk", "y_vcmd", "y_vpk"
        )
        label, act_name, act_unit = "Yaw (HT5036)", "vcmd", "mrad/s"

    if ref_k not in rows[0]:
        return

    en_rows = [r for r in rows if (r.get("g_en", 0) & en_bit) != 0]
    if len(en_rows) < 5:
        print(f"\n[{label}] 闭环帧数过少 ({len(en_rows)})。")
        return

    drefs: list[float] = [0.0]
    for i in range(1, len(en_rows)):
        dt_s = max(0.001, (en_rows[i]["t_ms"] - en_rows[i - 1]["t_ms"]) / 1000.0)
        drefs.append((en_rows[i][ref_k] - en_rows[i - 1][ref_k]) / dt_s)

    static_r = [en_rows[i] for i in range(len(en_rows)) if abs(en_rows[i].get(ch_k, 0)) <= 40 and abs(drefs[i]) <= 30.0]
    active_idx = [i for i in range(len(en_rows)) if abs(drefs[i]) > 100.0]
    active_r = [en_rows[i] for i in active_idx]

    print(f"\n[{label}] 闭环 {len(en_rows)}/{len(rows)} 帧:")
    if static_r:
        errs = [float(r[err_k]) for r in static_r]
        acts = [float(r.get(act_k, 0)) for r in static_r]
        act_std = statistics.pstdev(acts) if len(acts) >= 2 else 0.0
        print(
            f"  静止段 (n={len(static_r)}): |err|均={statistics.mean(abs(e) for e in errs):.1f} mrad | "
            f"RMS={_rms(errs):.1f} mrad | 峰epk={max(r.get(epk_k, abs(r[err_k])) for r in static_r)} mrad | "
            f"std({act_name})={act_std:.1f} {act_unit} | |rate|峰={max(abs(r.get(rpk_k if axis=='pitch' else rate_k, 0)) for r in static_r)} mrad/s"
        )
    if active_r:
        errs = [float(r[err_k]) for r in active_r]
        # Cross-correlation lag between dref and actual rate over whole closed-loop series
        best_lag = 0
        best_corr = -1e30
        rates = [float(r.get(rate_k, 0)) for r in en_rows]
        dts = [(en_rows[i]["t_ms"] - en_rows[i - 1]["t_ms"]) for i in range(1, len(en_rows)) if en_rows[i]["t_ms"] > en_rows[i - 1]["t_ms"]]
        dt_med_ms = statistics.median(dts) if dts else 20.0
        max_lag = min(15, len(en_rows) // 4)
        for lag in range(0, max_lag + 1):
            n = len(en_rows) - lag
            if n < 5:
                break
            corr = sum(drefs[i] * rates[i + lag] for i in range(n))
            if corr > best_corr:
                best_corr = corr
                best_lag = lag
        print(
            f"  运动段 (n={len(active_r)}): RMS={_rms(errs):.1f} mrad | "
            f"峰epk={max(r.get(epk_k, abs(r[err_k])) for r in active_r)} mrad | "
            f"峰{act_name}={max(r.get(apk_k, abs(r.get(act_k, 0))) for r in active_r)} {act_unit} | "
            f"滞后≈{best_lag * dt_med_ms:.0f} ms"
        )

    # Release-stop transients: stick drops from |ch| >= 150 to |ch| <= 40
    overshoots: list[float] = []
    settle_times: list[float] = []
    imu_k = "p_imu" if axis == "pitch" else "y_imu"
    for i in range(1, len(en_rows)):
        prev_ch = en_rows[i - 1].get(ch_k, 0)
        cur_ch = en_rows[i].get(ch_k, 0)
        if abs(prev_ch) >= 150 and abs(cur_ch) <= 40:
            sign = 1.0 if prev_ch > 0 else -1.0
            t0 = en_rows[i]["t_ms"]
            win = [r for r in en_rows[i:] if r["t_ms"] - t0 <= 800]
            if len(win) < 3:
                continue
            settled_ref = win[-1][ref_k]
            # Overshoot measured past settled ref along motion direction
            ovs = max(0.0, max(sign * (r[imu_k] - settled_ref) for r in win))
            overshoots.append(ovs)
            # Settle time: first time after which |err| <= 5 mrad continuously
            settle_ms = float(win[-1]["t_ms"] - t0)
            for j in range(len(win)):
                if all(abs(r[err_k]) <= 5 for r in win[j:]):
                    settle_ms = float(win[j]["t_ms"] - t0)
                    break
            settle_times.append(settle_ms)
    if overshoots:
        print(
            f"  松杆急停 ({len(overshoots)} 次): 最大过冲={max(overshoots):.1f} mrad | "
            f"最长稳定(<=5mrad)={max(settle_times):.0f} ms"
        )

    if axis == "yaw":
        dist = [r for r in en_rows if abs(r.get("ch0", 0)) <= 40 and abs(r.get("y_base", 0)) >= 100]
        if dist:
            print(
                f"  底盘扰动抑制 (n={len(dist)}): RMS(y_base)={_rms([float(r['y_base']) for r in dist]):.1f} mrad/s | "
                f"RMS(y_err)={_rms([float(r['y_err']) for r in dist]):.1f} mrad | "
                f"峰epk={max(r.get('y_epk', abs(r['y_err'])) for r in dist)} mrad"
            )


def analyze_csv(path: Path) -> int:
    rows, meta = _load_csv(path)
    if not rows:
        print(f"错误: {path} 无有效数据行")
        return 1
    dur_s = max(0.0, (rows[-1]["t_ms"] - rows[0]["t_ms"]) / 1000.0) if len(rows) >= 2 else 0.0
    hz = ((len(rows) - 1) / dur_s) if dur_s > 0.0 else 0.0
    print(f"=== 分析: {path} ({len(rows)} 帧, {dur_s:.2f} s, {hz:.1f} Hz) ===")
    for m in meta[:6]:
        print(" ", m)
    _analyze_axis(rows, "pitch")
    _analyze_axis(rows, "yaw")
    return 0


def cmd_show(args: argparse.Namespace) -> int:
    sock = _connect(args.mac, args.channel)
    dec = codecs.getincrementaldecoder("utf-8")("replace")
    try:
        _drain(sock, dec, 0.25)
        lines = _send_and_read(sock, dec, "gtune show", 0.7)
        print(_format_gtune(lines))
    finally:
        sock.close()
    return 0


def _apply_pairs_on_sock(sock: socket.socket, dec: codecs.IncrementalDecoder, pairs: list[str]) -> bool:
    """Apply `key=val` pairs in chunks of <=4 items / <=55 bytes on an open socket."""
    chunks: list[list[str]] = []
    cur: list[str] = []
    cur_len = len("gtune set")
    for pair in pairs:
        add_len = 1 + len(pair)
        if cur and (len(cur) >= 4 or cur_len + add_len > 55):
            chunks.append(cur)
            cur = [pair]
            cur_len = len("gtune set") + add_len
        else:
            cur.append(pair)
            cur_len += add_len
    if cur:
        chunks.append(cur)

    for chunk in chunks:
        line = "gtune set " + " ".join(chunk)
        resp = _send_and_read(sock, dec, line, 0.65)
        for ln in resp:
            if ln.startswith("[ERR]") or ln.startswith("[OK]"):
                print(ln, flush=True)
        if any(ln.startswith("[ERR]") for ln in resp):
            return False
        if not any("[OK] GTUNE queued" in ln for ln in resp):
            print(f"[ERR] 未收到确认: {line} | resp={resp}", flush=True)
            return False
    time.sleep(0.15)
    return True


def _ensure_armed_on_sock(sock: socket.socket, dec: codecs.IncrementalDecoder) -> None:
    st = _send_and_read(sock, dec, "gimbal status", 0.7)
    gm = next((ln for ln in st if ln.startswith("GIMBAL_MAIN,")), "")
    pd = next((ln for ln in st if ln.startswith("PITCH_DRIVE,")), "")
    yd = next((ln for ln in st if ln.startswith("YAW_DRIVE,")), "")
    imu = next((ln for ln in st if ln.startswith("GIMBAL_IMU,")), "")
    if "en=0x3" in gm and "fault=0x0" in gm:
        return
    if "ok=0" in imu and "cal=" in imu:
        print("等待 IMU 校准完成...", flush=True)
        for _ in range(6):
            time.sleep(0.5)
            st = _send_and_read(sock, dec, "gimbal status", 0.6)
            gm = next((ln for ln in st if ln.startswith("GIMBAL_MAIN,")), "")
            pd = next((ln for ln in st if ln.startswith("PITCH_DRIVE,")), "")
            yd = next((ln for ln in st if ln.startswith("YAW_DRIVE,")), "")
            if "en=0x3" in gm and "fault=0x0" in gm:
                return
            if "ok=1" in next((ln for ln in st if ln.startswith("GIMBAL_IMU,")), ""):
                break
    if "en=0x0" in gm and "stage=READY" in pd and "fault=0x0" in pd and "stage=READY" in yd and "fault=0x0" in yd:
        print("检测到双轴 READY 安全锁存，发送 gimbal clear 自动重武装...", flush=True)
        _send_and_read(sock, dec, "gimbal clear", 0.5)
        time.sleep(1.2)
        st = _send_and_read(sock, dec, "gimbal status", 0.6)
        gm = next((ln for ln in st if ln.startswith("GIMBAL_MAIN,")), "")
    print("PRE_STATUS:", gm, flush=True)


def cmd_set(args: argparse.Namespace) -> int:
    sock = _connect(args.mac, args.channel)
    dec = codecs.getincrementaldecoder("utf-8")("replace")
    try:
        _drain(sock, dec, 0.25)
        if not _apply_pairs_on_sock(sock, dec, list(args.pairs)):
            return 1
        readback = _send_and_read(sock, dec, "gtune show", 0.7)
        print(_format_gtune(readback), flush=True)
    finally:
        sock.close()
    return 0


def cmd_reset(args: argparse.Namespace) -> int:
    sock = _connect(args.mac, args.channel)
    dec = codecs.getincrementaldecoder("utf-8")("replace")
    try:
        _drain(sock, dec, 0.25)
        resp = _send_and_read(sock, dec, "gtune reset", 0.7)
        for ln in resp:
            if ln.startswith("[ERR]") or ln.startswith("[OK]"):
                print(ln)
        time.sleep(0.15)
        readback = _send_and_read(sock, dec, "gtune show", 0.7)
        print(_format_gtune(readback))
    finally:
        sock.close()
    return 0


def cmd_capture(args: argparse.Namespace) -> int:
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    label = "".join(c if (c.isalnum() or c in "-_") else "_" for c in args.label)
    out_path = LOG_DIR / f"{ts}_{args.mode}_{label}.csv"

    sock = _connect(args.mac, args.channel)
    dec = codecs.getincrementaldecoder("utf-8")("replace")
    meta_lines: list[str] = []
    cols_map = {k: list(v) for k, v in DEFAULT_COLS.items()}
    target_tag = {"pitch": "MTP", "yaw": "MTY", "gimbal": "MT2"}[args.mode]
    captured: list[dict[str, int]] = []
    buf = ""
    try:
        _drain(sock, dec, 0.25)
        if args.clear_if_ready:
            _ensure_armed_on_sock(sock, dec)
        if args.set:
            if not _apply_pairs_on_sock(sock, dec, list(args.set)):
                return 1
        gt = _send_and_read(sock, dec, "gtune show", 0.6)
        for ln in gt:
            if ln.startswith("GTUNE_"):
                meta_lines.append("# " + ln)
        print(_format_gtune(gt), flush=True)

        resp = _send_and_read(sock, dec, f"bt mode {args.mode}", 0.5)
        for ln in resp:
            if ln.startswith(("MTHDR,", "MTCOLS,", "MTPARAM_")):
                meta_lines.append("# " + ln)
                if ln.startswith("MTCOLS,"):
                    parts = ln.split(",")
                    if len(parts) >= 3:
                        cols_map[parts[1]] = parts[2:]

        if args.period is not None:
            _send_and_read(sock, dec, f"bt period {args.period}", 0.35)

        print(f"\n开始采集 mode={args.mode} duration={args.duration:.1f}s -> {out_path}", flush=True)
        t_end = time.time() + args.duration
        while time.time() < t_end:
            try:
                chunk = sock.recv(4096)
                if not chunk:
                    break
                buf += dec.decode(chunk)
            except socket.timeout:
                continue
            buf = buf.replace("\r", "\n")
            while "\n" in buf:
                line, buf = buf.split("\n", 1)
                s = line.strip()
                if not s:
                    continue
                if s.startswith(("MTHDR,", "MTCOLS,", "MTPARAM_")):
                    meta_lines.append("# " + s)
                    if s.startswith("MTCOLS,"):
                        parts = s.split(",")
                        if len(parts) >= 3:
                            cols_map[parts[1]] = parts[2:]
                    continue
                if s.startswith(target_tag + ","):
                    cols = cols_map.get(target_tag, [])
                    vals = s.split(",")[1:]
                    if len(vals) == len(cols):
                        try:
                            captured.append({k: int(v) for k, v in zip(cols, vals)})
                        except ValueError:
                            pass
    finally:
        try:
            sock.sendall(b"bt mode hw\r\n")
            time.sleep(0.15)
        except Exception:
            pass
        sock.close()

    if not captured:
        print("错误: 未采集到任何有效数据帧。")
        return 1

    cols = cols_map[target_tag]
    with out_path.open("w", encoding="utf-8", newline="") as f:
        for m in meta_lines:
            f.write(m + "\n")
        writer = csv.DictWriter(f, fieldnames=cols)
        writer.writeheader()
        for row in captured:
            writer.writerow(row)

    print(f"已保存 {len(captured)} 帧到 {out_path}\n")
    if args.fit_gravity:
        return fit_gravity_rows(captured, angle_col=args.angle_col)
    return analyze_csv(out_path)


def main() -> int:
    parser = argparse.ArgumentParser(description="Live Bluetooth gimbal tuning tool")
    parser.add_argument("--mac", default=DEFAULT_MAC)
    parser.add_argument("--channel", type=int, default=DEFAULT_CHANNEL)
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("show", help="Read current RAM gtune parameters")
    p_set = sub.add_parser("set", help="Set RAM gtune parameters (e.g. p_kp=25 p_kv=1.2)")
    p_set.add_argument("pairs", nargs="+")
    sub.add_parser("reset", help="Reset RAM gtune parameters to compiled defaults")

    p_cap = sub.add_parser("capture", help="Capture telemetry CSV and analyze")
    p_cap.add_argument("--mode", choices=["pitch", "yaw", "gimbal"], required=True)
    p_cap.add_argument("--duration", type=float, default=10.0)
    p_cap.add_argument("--period", type=int, default=None)
    p_cap.add_argument("--label", default="run")
    p_cap.add_argument("--fit-gravity", action="store_true")
    p_cap.add_argument("--angle-col", choices=["p_mech", "p_imu"], default="p_mech")
    p_cap.add_argument("--clear-if-ready", action="store_true")
    p_cap.add_argument("--set", nargs="+", default=None, help="Apply key=val pairs on the same socket before capture")

    p_ana = sub.add_parser("analyze", help="Analyze saved CSV")
    p_ana.add_argument("csv", type=Path)

    p_fit = sub.add_parser("fit-gravity", help="Fit Pitch gravity cos/sin from saved CSV")
    p_fit.add_argument("csv", type=Path)
    p_fit.add_argument("--angle-col", choices=["p_mech", "p_imu"], default="p_mech")

    args = parser.parse_args()
    try:
        if args.cmd == "show":
            return cmd_show(args)
        if args.cmd == "set":
            return cmd_set(args)
        if args.cmd == "reset":
            return cmd_reset(args)
        if args.cmd == "capture":
            return cmd_capture(args)
        if args.cmd == "analyze":
            return analyze_csv(args.csv)
        if args.cmd == "fit-gravity":
            rows, _ = _load_csv(args.csv)
            return fit_gravity_rows(rows, angle_col=args.angle_col)
    except RuntimeError as e:
        print(f"错误: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
