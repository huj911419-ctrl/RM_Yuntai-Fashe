#!/usr/bin/env python3
"""Bounded real-hardware per-wheel PID auto-tuner for friction_bench over USB CDC.

Safety guardrails:
  - Runs one wheel at a time (or all 3 sequentially) using `source usb`, `off`,
    `pid <wheel> <kp> <ki> 0 <limit>`, `log 2`, `log period 20`, and `set` keepalive.
  - Enforces hard bounds on Kp (<= 4.5), Ki (<= 1.2), Kd (= 0), and current limit (<= 14000).
  - Immediately sends `off` on fault, temperature >= max_temp, overspeed (> target + 600 RPM),
    serial error, or Ctrl+C.
  - Never flashes firmware or modifies source files automatically; only saves logs/report
    and prints recommended per-wheel FRICTION_MOTOR_CONFIGS values for user review.
"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import statistics
import sys
import time


KP_HARD_MAX = 4.5
KI_HARD_MAX = 1.2
CURRENT_HARD_MAX = 14000.0
RPM_HARD_MAX = 7000.0


def parse_fs(line: str) -> dict | None:
    if not line.startswith("FS,"):
        return None
    parts = line.split(",")
    if len(parts) < 17:
        return None
    try:
        return {
            "seq": int(parts[1]),
            "sample_ms": int(parts[3]),
            "fresh": int(parts[6]),
            "fault": int(parts[9]),
            "active_fault": int(parts[10]),
            "enabled_mask": int(parts[12]),
            "ready_mask": int(parts[14]),
        }
    except ValueError:
        return None


def parse_fw(line: str) -> dict | None:
    if not line.startswith("FW,"):
        return None
    parts = line.split(",")
    if len(parts) < 20:
        return None
    try:
        return {
            "seq": int(parts[1]),
            "wheel": int(parts[2]),
            "en": int(parts[3]),
            "valid": int(parts[4]),
            "temp_c": int(parts[6]),
            "target_rpm": int(parts[7]) / 1000.0,
            "ref_rpm": int(parts[8]) / 1000.0,
            "actual_rpm": int(parts[9]) / 1000.0,
            "track_err": int(parts[10]) / 1000.0,
            "final_err": int(parts[11]) / 1000.0,
            "out_raw": float(parts[12]),
            "sat": int(parts[18]),
        }
    except ValueError:
        return None


def score_samples(samples: list[dict], target_rpm: float, tail_s: float = 0.8) -> dict:
    valid = [s for s in samples if s["en"] == 1 and s["valid"] == 1]
    if len(valid) < 10:
        return {"ok": False, "reason": f"insufficient_samples({len(valid)})", "score": 1e9}

    t_end = valid[-1]["t"]
    tail = [s for s in valid if s["t"] >= t_end - tail_s]
    if len(tail) < 5:
        tail = valid[-5:]

    track_rmse = math.sqrt(sum(s["track_err"] ** 2 for s in valid) / len(valid))
    tail_rmse = math.sqrt(sum(s["final_err"] ** 2 for s in tail) / len(tail))
    tail_bias = sum(s["final_err"] for s in tail) / len(tail)
    tail_std = statistics.pstdev([s["actual_rpm"] for s in tail]) if len(tail) > 1 else 0.0
    out_std = statistics.pstdev([s["out_raw"] for s in tail]) if len(tail) > 1 else 0.0
    overshoot = max(0.0, max(s["actual_rpm"] for s in valid) - target_rpm)
    peak_out = max(abs(s["out_raw"]) for s in valid)
    sat_ratio = sum(1 for s in valid if s["sat"] != 0) / len(valid)
    max_temp = max(s["temp_c"] for s in valid)

    # Composite cost: lower is better (balances steady accuracy, smoothness, overshoot, and effort ripple).
    score = (
        tail_rmse / 20.0
        + track_rmse / 60.0
        + overshoot / 40.0
        + tail_std / 15.0
        + out_std / 400.0
        + sat_ratio * 2.0
    )
    return {
        "ok": True,
        "samples": len(valid),
        "tail_samples": len(tail),
        "tail_rmse": round(tail_rmse, 2),
        "tail_bias": round(tail_bias, 2),
        "tail_std": round(tail_std, 2),
        "track_rmse": round(track_rmse, 2),
        "overshoot": round(overshoot, 2),
        "out_std": round(out_std, 1),
        "peak_out": round(peak_out, 1),
        "sat_pct": round(sat_ratio * 100.0, 1),
        "max_temp": max_temp,
        "score": round(score, 4),
    }


def run_candidate(ser, raw_log, wheel: int, kp: float, ki: float, limit: float,
                  target_rpm: float, hold_s: float, cool_s: float, max_temp: int) -> dict:
    def send(cmd: str) -> None:
        ser.write((cmd + "\n").encode("ascii"))

    def drain_lines(buf: bytearray) -> list[str]:
        chunk = ser.read(4096)
        if chunk:
            buf.extend(chunk)
        lines = []
        while b"\n" in buf:
            raw_line, _, rest = buf.partition(b"\n")
            buf[:] = rest
            text = raw_line.decode("utf-8", errors="replace").strip()
            if text:
                raw_log.write(f"{time.time():.3f} {text}\n")
                lines.append(text)
        return lines

    buf = bytearray()
    # 1. Stop and wait coast-down before modifying RAM PID
    send("off")
    t_cool = time.monotonic()
    while time.monotonic() - t_cool < cool_s:
        drain_lines(buf)
        time.sleep(0.03)

    # 2. Apply candidate PID for this wheel
    pid_cmd = f"pid {wheel} {kp:.3f} {ki:.3f} 0 {limit:.0f}"
    send(pid_cmd)
    pid_ok = False
    t_wait = time.monotonic()
    while time.monotonic() - t_wait < 0.6:
        for line in drain_lines(buf):
            if "[OK]" in line and "pid" in line.lower() or "QUEUED" in line:
                pid_ok = True
        if pid_ok:
            break
        time.sleep(0.02)

    # Fresh off to satisfy rearm before step run
    send("off")
    time.sleep(0.12)
    drain_lines(buf)

    # 3. Run single-wheel step with 60 ms keepalive
    mask = 1 << (wheel - 1)
    rpms = [0, 0, 0]
    rpms[wheel - 1] = int(round(target_rpm))
    set_cmd = f"set {mask} {rpms[0]} {rpms[1]} {rpms[2]}"

    samples: list[dict] = []
    abort_reason = None
    t0 = time.monotonic()
    next_send = t0
    while True:
        now = time.monotonic()
        elapsed = now - t0
        if elapsed >= hold_s:
            break
        if now >= next_send:
            send(set_cmd)
            next_send = now + 0.06

        for line in drain_lines(buf):
            fs = parse_fs(line)
            if fs is not None and elapsed > 0.25 and fs["fault"] != 0:
                abort_reason = f"board_fault(0x{fs['fault']:x})"
                break
            fw = parse_fw(line)
            if fw is not None and fw["wheel"] == wheel:
                fw["t"] = elapsed
                samples.append(fw)
                if fw["temp_c"] >= max_temp:
                    abort_reason = f"over_temp({fw['temp_c']}C)"
                    break
                if fw["actual_rpm"] > target_rpm + 600.0:
                    abort_reason = f"overspeed({fw['actual_rpm']:.0f}RPM)"
                    break
        if abort_reason:
            break
        time.sleep(0.01)

    send("off")
    time.sleep(0.15)
    drain_lines(buf)

    if abort_reason:
        return {"ok": False, "reason": abort_reason, "kp": kp, "ki": ki, "score": 1e9}

    metrics = score_samples(samples, target_rpm)
    metrics["kp"] = kp
    metrics["ki"] = ki
    return metrics


def parse_float_list(text: str) -> list[float]:
    return [float(x.strip()) for x in text.split(",") if x.strip()]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0", help="Board USB CDC serial port")
    parser.add_argument("--wheels", default="1,2,3", help="Comma-separated wheel indices (1..3)")
    parser.add_argument("--target-rpm", type=float, default=3000.0, help="Step target RPM (500..7000)")
    parser.add_argument("--kp", default="1.6,2.2,3.0", help="Comma-separated Kp candidates (<= 4.5)")
    parser.add_argument("--ki", default="0.05,0.20,0.45", help="Comma-separated Ki candidates (<= 1.2)")
    parser.add_argument("--current-limit", type=float, default=14000.0, help="C620 current limit raw (<= 14000)")
    parser.add_argument("--hold-s", type=float, default=2.2, help="Step hold time per candidate (seconds)")
    parser.add_argument("--cool-s", type=float, default=1.2, help="Coast-down pause between candidates (seconds)")
    parser.add_argument("--max-temp", type=int, default=60, help="Abort temperature threshold (C)")
    parser.add_argument("--output", type=Path, default=None, help="Output directory for logs and report")
    args = parser.parse_args()

    wheels = [int(x.strip()) for x in args.wheels.split(",") if x.strip()]
    kp_list = parse_float_list(args.kp)
    ki_list = parse_float_list(args.ki)

    if not wheels or any(w not in (1, 2, 3) for w in wheels):
        sys.exit("Error: --wheels must be a subset of 1,2,3")
    if not (500.0 <= args.target_rpm <= RPM_HARD_MAX):
        sys.exit(f"Error: --target-rpm must be in [500, {RPM_HARD_MAX}]")
    if any(not (0.1 <= k <= KP_HARD_MAX) for k in kp_list):
        sys.exit(f"Error: Kp candidates must be in [0.1, {KP_HARD_MAX}]")
    if any(not (0.0 <= k <= KI_HARD_MAX) for k in ki_list):
        sys.exit(f"Error: Ki candidates must be in [0.0, {KI_HARD_MAX}]")
    if not (1000.0 <= args.current_limit <= CURRENT_HARD_MAX):
        sys.exit(f"Error: --current-limit must be in [1000, {CURRENT_HARD_MAX}]")

    import serial

    out_dir = args.output or Path("logs") / f"auto_tune_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    out_dir.mkdir(parents=True, exist_ok=True)
    raw_log_path = out_dir / "raw_usb.log"

    ser = serial.Serial(args.port, 115200, timeout=0.02)
    results: dict[int, list[dict]] = {w: [] for w in wheels}

    try:
        ser.dtr = True
        time.sleep(0.3)
        ser.reset_input_buffer()
        with raw_log_path.open("w", encoding="utf-8") as raw_log:
            ser.write(b"\n")
            time.sleep(0.15)
            ser.read(4096)
            src_ok = False
            for _ in range(3):
                ser.write(b"source usb\n")
                time.sleep(0.2)
                reply = ser.read(4096).decode("utf-8", errors="replace")
                raw_log.write(reply)
                if "source=USB" in reply or "FRSOURCE," in reply:
                    src_ok = True
                    break
            if not src_ok:
                print("警告: 未收到 source=USB 回执，请确认串口无其他程序占用。")

            for init_cmd in ["off", "feed off", "log 2", "log period 20"]:
                ser.write((init_cmd + "\n").encode("ascii"))
                time.sleep(0.15)
                raw_log.write(ser.read(4096).decode("utf-8", errors="replace"))

            # Pre-flight check: verify requested wheels are online before sweeping
            need_mask = sum(1 << (w - 1) for w in wheels)
            online_mask = 0
            t_chk = time.monotonic()
            chk_buf = bytearray()
            while time.monotonic() - t_chk < 1.0:
                chunk = ser.read(4096)
                if chunk:
                    chk_buf.extend(chunk)
                while b"\n" in chk_buf:
                    rl, _, rest = chk_buf.partition(b"\n")
                    chk_buf[:] = rest
                    txt = rl.decode("utf-8", errors="replace").strip()
                    fs = parse_fs(txt)
                    if fs is not None:
                        online_mask = int(txt.split(",")[13])
                if (online_mask & need_mask) == need_mask:
                    break
                time.sleep(0.02)
            if (online_mask & need_mask) != need_mask:
                raise RuntimeError(
                    f"起跑自检失败: online_mask=0x{online_mask:x}, 需要 0x{need_mask:x}。"
                    "请检查三摩擦轮电调 24V 供电与 CAN1 接线后重试。"
                )

            total = len(wheels) * len(kp_list) * len(ki_list)
            step_idx = 0
            for w in wheels:
                print(f"\n=== 开始自动调参 F{w} (目标 {args.target_rpm:.0f} RPM, 共 {len(kp_list)*len(ki_list)} 组) ===")
                for kp in kp_list:
                    for ki in ki_list:
                        step_idx += 1
                        print(f"[{step_idx}/{total}] F{w} 测试 Kp={kp:.2f}, Ki={ki:.2f} ...", end=" ", flush=True)
                        res = run_candidate(
                            ser, raw_log, w, kp, ki, args.current_limit,
                            args.target_rpm, args.hold_s, args.cool_s, args.max_temp,
                        )
                        results[w].append(res)
                        if res["ok"]:
                            print(
                                f"score={res['score']:.3f} | tail_rmse={res['tail_rmse']:.1f} "
                                f"bias={res['tail_bias']:+.1f} std={res['tail_std']:.1f} "
                                f"over={res['overshoot']:.1f} out_std={res['out_std']:.0f} "
                                f"temp={res['max_temp']}C"
                            )
                        else:
                            print(f"ABORT/FAIL: {res['reason']}")
                            if res["reason"].startswith(("over_temp", "overspeed")):
                                raise RuntimeError(f"Safety abort on F{w}: {res['reason']}")
    finally:
        for stop_cmd in ["off", "feed off", "log 1"]:
            try:
                ser.write((stop_cmd + "\n").encode("ascii"))
                time.sleep(0.08)
            except Exception:
                pass
        ser.close()

    best = {}
    print("\n================ 自动调参结果汇总 ================")
    for w in wheels:
        valid_runs = sorted([r for r in results[w] if r["ok"]], key=lambda r: r["score"])
        if not valid_runs:
            print(f"F{w}: 无合格候选")
            continue
        top = valid_runs[0]
        best[w] = top
        print(
            f"F{w} 最优: Kp={top['kp']:.2f}, Ki={top['ki']:.2f} | "
            f"score={top['score']:.3f}, tail_rmse={top['tail_rmse']:.1f} RPM, "
            f"bias={top['tail_bias']:+.1f} RPM, over={top['overshoot']:.1f} RPM, "
            f"out_std={top['out_std']:.0f}"
        )

    if len(best) == 3:
        print("\n可直接参考写回 application/friction_bench/friction_config.h:")
        print("#define FRICTION_MOTOR_CONFIGS { \\")
        for w in (1, 2, 3):
            comma = "," if w < 3 else " "
            print(
                f"    {{.can_bus = 1, .id = {w}, .direction = 1, "
                f".kp = {best[w]['kp']:.2f}f, .ki = {best[w]['ki']:.2f}f, "
                f".current_limit = {args.current_limit:.1f}f}}{comma} \\"
            )
        print("}")

    report_path = out_dir / "report.json"
    report_path.write_text(
        json.dumps({"target_rpm": args.target_rpm, "results": results, "best": best}, indent=2, ensure_ascii=False),
        encoding="utf-8",
    )
    print(f"\n完整日志与报告已保存到: {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
