#!/usr/bin/env python3
"""Read-only live monitor and torque evaluator for the 4310 feeder on /dev/ttyACM0.

Supports both single-shot (`FEEDER_STATE`) and continuous jog (`FEEDER_JOG`)
telemetry without changing control source (DT7 remote stays active).
Logs every shot, jog effort distribution, and jam-reverse recovery to CSV,
and prints a full torque-suitability verdict on exit (Ctrl+C).
"""

from __future__ import annotations

import argparse
import csv
import re
import statistics
import sys
import time
from datetime import datetime
from pathlib import Path

STATE_RE = re.compile(
    r"FEEDER_STATE,(\w+),fault=(\d+),indexes=(\d+),rejected=(\d+),"
    r"effort_milli=(-?\d+),target_mrad=(-?\d+),enabled=(\d+)"
)
DRIVE_RE = re.compile(
    r"FEEDER_DRIVE,state=(\d+),fault=(\d+),available=(\d+),fb=(\d+),"
    r"mode=(\d+),ref=(\d+),angle_mrad=(-?\d+),rate_mrad_s=(-?\d+),temp_c=(-?\d+)"
)
JOG_RE = re.compile(
    r"FEEDER_JOG,active=(\d+),rev=(\d+),jam=(\d+),retries=(\d+),"
    r"effort_milli=(-?\d+),target_mrad_s=(-?\d+)"
)


def parse_state(line: str) -> dict | None:
    m = STATE_RE.search(line)
    if not m:
        return None
    return {
        "state": m.group(1),
        "fault": int(m.group(2)),
        "indexes": int(m.group(3)),
        "rejected": int(m.group(4)),
        "effort_milli": int(m.group(5)),
        "target_mrad": int(m.group(6)),
        "enabled": int(m.group(7)),
    }


def parse_drive(line: str) -> dict | None:
    m = DRIVE_RE.search(line)
    if not m:
        return None
    return {
        "drive_state": int(m.group(1)),
        "drive_fault": int(m.group(2)),
        "available": int(m.group(3)),
        "angle_rad": int(m.group(7)) / 1000.0,
        "rate_rad_s": int(m.group(8)) / 1000.0,
        "temp_c": int(m.group(9)) / 1000.0,
    }


def parse_jog(line: str) -> dict | None:
    m = JOG_RE.search(line)
    if not m:
        return None
    return {
        "active": int(m.group(1)),
        "rev": int(m.group(2)),
        "jam": int(m.group(3)),
        "retries": int(m.group(4)),
        "effort_milli": int(m.group(5)),
        "target_rad_s": int(m.group(6)) / 1000.0,
    }


def evaluate_torque(shots: list[dict], jog_efforts: list[int], jog_reverses: int,
                    jog_jams: int, max_temp: float, torque_limit_nm: float) -> list[str]:
    lines = []
    if shots:
        peaks = [s["peak_effort"] for s in shots]
        durations = [s["duration_ms"] for s in shots]
        total_rev = sum(s["reverses"] for s in shots)
        avg_peak = sum(peaks) / len(peaks)
        max_peak = max(peaks)
        avg_dur = sum(durations) / len(durations)
        lines.append(
            f"[单发统计] {len(shots)} 发 | 平均耗时 {avg_dur:.0f} ms | "
            f"平均峰值 {avg_peak:.0f}/1000 ({torque_limit_nm*avg_peak/1000:.2f} Nm) | "
            f"最高峰值 {max_peak}/1000 ({torque_limit_nm*max_peak/1000:.2f} Nm) | "
            f"反转 {total_rev} 次"
        )

    if jog_efforts:
        sorted_eff = sorted(jog_efforts)
        p50 = statistics.median(sorted_eff)
        p95 = sorted_eff[min(len(sorted_eff) - 1, int(len(sorted_eff) * 0.95))]
        j_max = sorted_eff[-1]
        lines.append(
            f"[连转统计] {len(jog_efforts)} 帧有效采样 | 中位出力 {p50:.0f}/1000 ({torque_limit_nm*p50/1000:.2f} Nm) | "
            f"P95 出力 {p95}/1000 ({torque_limit_nm*p95/1000:.2f} Nm) | "
            f"峰值 {j_max}/1000 ({torque_limit_nm*j_max/1000:.2f} Nm) | "
            f"自动反转 {jog_reverses} 次 | 死卡锁死 {jog_jams} 次"
        )

    lines.append(f"[电机温度] 最高 {max_temp:.1f}°C")

    # Combined verdict
    peak_overall = max([s["peak_effort"] for s in shots] + (jog_efforts or [0]))
    median_jog = statistics.median(jog_efforts) if jog_efforts else 0

    if not shots and not jog_efforts:
        lines.append("结论: 未采集到拨盘运动数据，请操作单发或连转后再按 Ctrl+C。")
        return lines

    if jog_jams > 0 or (shots and any(s["reverses"] > 0 for s in shots)) or median_jog >= 650 or peak_overall >= 830:
        rec = min(3.0, round(torque_limit_nm + 0.5, 1))
        lines.append(
            f"结论: 当前 {torque_limit_nm:.1f} Nm 余量偏紧（日常推弹中位出力已达 {median_jog:.0f}/1000 或已触及 850 堵转/锁死线）。"
        )
        lines.append(
            f"建议: 把 feeder_bench_config.h 中三处 {torque_limit_nm:.1f}f 提高到 {rec:.1f}f，"
            "同时把 rate_kp / rate_ki 按比例略降 ~15% 防抖。"
        )
    elif peak_overall < 380 and median_jog < 250:
        lines.append(
            f"结论: 当前 {torque_limit_nm:.1f} Nm 余量很大（全程最高仅用到 {peak_overall/10:.0f}%）。"
        )
        lines.append(
            "建议: 推弹非常轻松，可保持 1.8 Nm；若担心实弹硬卡顶伤打印件，可把 jam_effort 从 0.85f 降到 0.70f。"
        )
    else:
        lines.append(
            f"结论: 当前 {torque_limit_nm:.1f} Nm 非常合适（负载峰值落在 38%~82% 黄金区间，兼顾推力与防卡弹保护）。"
        )
        lines.append("建议: 力矩上限无需修改，直接定版即可。")

    if max_temp >= 60.0:
        lines.append(f"注意: 电机温度已达 {max_temp:.1f}°C，连续高频供弹需留意散热。")
    return lines


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0", help="Board USB CDC port")
    parser.add_argument("--torque-limit", type=float, default=1.8, help="Configured FEEDER_TORQUE_LIMIT_NM")
    parser.add_argument("--interval-ms", type=int, default=40, help="Polling interval in ms (default 40ms = 25Hz)")
    parser.add_argument("--duration", type=float, default=0.0, help="Auto-stop seconds (0 = until Ctrl+C)")
    args = parser.parse_args()

    import serial

    out_dir = Path("logs")
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / f"feeder_monitor_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"

    ser = serial.Serial(args.port, 115200, timeout=0.01)
    shots: list[dict] = []
    jog_efforts: list[int] = []
    max_temp = 0.0
    global_peak_effort = 0
    jog_reverses = 0
    jog_jams = 0

    in_shot = False
    shot_start_t = 0.0
    shot_peak_effort = 0
    shot_peak_rate = 0.0
    shot_reverses = 0
    prev_state = ""
    prev_jog_rev = 0
    prev_jog_jam = 0

    print(f"已连接 {args.port}（只读监测，不抢占 DT7 遥控权）| 力矩上限基准: {args.torque_limit:.2f} Nm")
    print("直接用遥控器操作单发（拨轮向下）或连转（拨轮向上），按 Ctrl+C 结束并生成评估报告。\n")

    t_begin = time.monotonic()
    next_poll = t_begin
    buf = bytearray()
    cur_state: dict | None = None
    cur_drive: dict | None = None

    try:
        ser.dtr = True
        time.sleep(0.15)
        ser.reset_input_buffer()
        with csv_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "t_s", "mode", "state", "fault", "indexes", "effort_milli", "torque_cmd_nm",
                "angle_rad", "rate_rad_s", "temp_c", "jog_rev", "jog_jam", "jog_retries",
            ])
            while True:
                now = time.monotonic()
                if args.duration > 0.0 and now - t_begin >= args.duration:
                    break
                if now >= next_poll:
                    ser.write(b"feed status\n")
                    next_poll = now + args.interval_ms / 1000.0

                chunk = ser.read(4096)
                if chunk:
                    buf.extend(chunk)
                while b"\n" in buf:
                    raw, _, rest = buf.partition(b"\n")
                    buf[:] = rest
                    line = raw.decode("utf-8", errors="replace").strip()

                    st = parse_state(line)
                    if st is not None:
                        cur_state = st
                        continue

                    dr = parse_drive(line)
                    if dr is not None:
                        cur_drive = dr
                        continue

                    jg = parse_jog(line)
                    if jg is not None and cur_state is not None and cur_drive is not None:
                        t_rel = now - t_begin
                        temp = cur_drive["temp_c"]
                        rate = cur_drive["rate_rad_s"]
                        state_name = cur_state["state"]
                        if temp > max_temp:
                            max_temp = temp

                        is_jog = jg["active"] == 1 or jg["jam"] == 1
                        active_eff = abs(jg["effort_milli"]) if is_jog else abs(cur_state["effort_milli"])
                        mode_name = "JOG" if is_jog else state_name
                        nm = args.torque_limit * active_eff / 1000.0

                        if active_eff > global_peak_effort:
                            global_peak_effort = active_eff
                        if jg["active"] == 1 and jg["rev"] == 0:
                            jog_efforts.append(active_eff)

                        if jg["rev"] == 1 and prev_jog_rev == 0:
                            jog_reverses += 1
                            print(f"\r[连转反转 #{jog_reverses}] t={t_rel:.1f}s 触发自动退弹 (retry={jg['retries']})          ")
                        if jg["jam"] == 1 and prev_jog_jam == 0:
                            jog_jams += 1
                            print(f"\r[连转锁死 #{jog_jams}] t={t_rel:.1f}s 连续反转{jg['retries']}次仍卡死，已停机保护          ")
                        prev_jog_rev = jg["rev"]
                        prev_jog_jam = jg["jam"]

                        writer.writerow([
                            f"{t_rel:.3f}", mode_name, state_name, cur_state["fault"], cur_state["indexes"],
                            jg["effort_milli"] if is_jog else cur_state["effort_milli"], f"{nm:.3f}",
                            f"{cur_drive['angle_rad']:.3f}", f"{rate:.3f}", f"{temp:.1f}",
                            jg["rev"], jg["jam"], jg["retries"],
                        ])

                        # Single-shot tracking
                        if state_name in ("ADVANCE", "REVERSE", "SETTLE"):
                            if not in_shot:
                                in_shot = True
                                shot_start_t = now
                                shot_peak_effort = abs(cur_state["effort_milli"])
                                shot_peak_rate = abs(rate)
                                shot_reverses = 0
                            else:
                                shot_peak_effort = max(shot_peak_effort, abs(cur_state["effort_milli"]))
                                shot_peak_rate = max(shot_peak_rate, abs(rate))
                            if state_name == "REVERSE" and prev_state != "REVERSE":
                                shot_reverses += 1
                        elif in_shot:
                            dur_ms = int((now - shot_start_t) * 1000.0)
                            rec = {
                                "idx": len(shots) + 1,
                                "duration_ms": dur_ms,
                                "peak_effort": shot_peak_effort,
                                "peak_rate": shot_peak_rate,
                                "reverses": shot_reverses,
                            }
                            shots.append(rec)
                            shot_nm = args.torque_limit * shot_peak_effort / 1000.0
                            print(
                                f"\r[单发 #{rec['idx']}] 耗时={dur_ms:4d}ms | "
                                f"峰值={shot_peak_effort:4d}/1000 ({shot_nm:.2f}Nm) | "
                                f"反转={shot_reverses}次 | 温度={temp:.1f}C          "
                            )
                            in_shot = False
                        prev_state = state_name

                        peak_nm = args.torque_limit * global_peak_effort / 1000.0
                        sys.stdout.write(
                            f"\r实时 | 模式:{mode_name:<7s} | 出力:{active_eff:4d}/1000 ({nm:.2f}Nm) | "
                            f"总峰值:{global_peak_effort:4d} ({peak_nm:.2f}Nm) | "
                            f"转速:{rate:+5.2f} rad/s | 温度:{temp:4.1f}C | 单发:{cur_state['indexes']}  "
                        )
                        sys.stdout.flush()
                time.sleep(0.005)
    except KeyboardInterrupt:
        print("\n")
    finally:
        ser.close()

    print("\n================ 拨盘力矩评估报告 ================")
    for line in evaluate_torque(shots, jog_efforts, jog_reverses, jog_jams, max_temp, args.torque_limit):
        print(line)
    print(f"原始采样 CSV 已保存: {csv_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
