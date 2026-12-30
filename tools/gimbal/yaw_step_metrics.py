#!/usr/bin/env python3
"""Measure single 500 Hz YREC pulses offline. No device I/O.

All *_ms event times are board ticks except settle_ms (elapsed from the first
zero y_vref at release). Errors are relative to the final raw position target.
Initial error is target minus IMU; stop/end errors are signed in the motion
direction, positive for overshoot. A clipped start reports only the visible
reference span, not a reconstructed pulse. Tail RMS uses the last 150 samples.
Overshoot is in the commanded direction from release onwards. Rebound is the
opposite excursion across target after that peak. Max retreat measures any
backward travel after reference stop, even short of target. Lag is maximum shortfall
between reference stop and first arrival. A held error is not overshoot.
"""
import argparse
import csv
import math
from pathlib import Path
import sys

MASK = 0xffffffff
PERIOD = 2
WINDOW = 300
FIELDS = ("idx", "t_ms", "fb_age_ms", "imu_age_ms", "ht_fb_cnt", "ch0_milli",
          "y_ref_mrad", "y_imu_mrad", "y_mech_mrad", "y_wrate", "y_jvel",
          "y_vcmd", "y_vref", "flags", "ht_mode")


def _read(path):
    info = {}
    data = []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for raw in stream:
            line = raw.strip()
            if line.startswith("# YREC_INFO,"):
                if info:
                    raise ValueError("multiple YREC_INFO records")
                info = dict(token.split("=", 1) for token in line.split(",")[1:] if "=" in token)
            elif line and not line.startswith("#"):
                data.append(line)
    reader = csv.DictReader(data)
    if not info or not set(FIELDS).issubset(reader.fieldnames or ()):
        raise ValueError("expected YREC_INFO and YREC data columns")
    try:
        rows = [{k: int(r[k]) for k in FIELDS} for r in reader]
        trigger = int(info["trig"])
        if (int(info["count"]) != len(rows) or not 0 < trigger < len(rows)
                or rows[trigger]["t_ms"] != int(info["trig_ms"])
                or any(r["idx"] != i for i, r in enumerate(rows))):
            raise ValueError("invalid YREC count, index or trigger")
    except (TypeError, KeyError) as exc:
        raise ValueError("incomplete YREC data") from exc
    return rows, trigger


def analyze(path: Path) -> dict:
    rows, trig = _read(Path(path))
    # The pre-trigger ring can start with the previous frozen trial. Only
    # discard a disconnected prefix, never silently splice a gap in a pulse.
    cut = 0
    for i in range(1, trig):
        if ((rows[i]["t_ms"] - rows[i - 1]["t_ms"]) & MASK) > WINDOW:
            cut = i
    rows = rows[cut:]
    trig -= cut
    ch = [r["ch0_milli"] for r in rows]
    active = [i for i, c in enumerate(ch) if abs(c) >= 120]
    if not active or active != list(range(active[0], trig)) or len({ch[i] for i in active}) != 1:
        raise ValueError("expected a single constant pulse ending at trigger")
    start = active[0]
    stop = next((i for i in range(trig, len(rows)) if rows[i]["y_vref"] == 0), None)
    if stop is None or any(r["y_vref"] for r in rows[stop:]):
        raise ValueError("missing hold or multiple movements")
    final = rows[-1]["y_ref_mrad"]
    if any(r["y_ref_mrad"] != final for r in rows[stop:]):
        raise ValueError("reference changed during hold")
    first_step = abs(rows[1]["y_vref"] - rows[0]["y_vref"])
    clipped = start == 0 and abs(rows[0]["y_vref"]) > first_step + 1
    origin = rows[max(0, start - 1)]
    delta = final - origin["y_ref_mrad"]
    if not delta:
        raise ValueError("zero reference displacement")
    sign = 1 if delta > 0 else -1
    if any(sign * r["y_vref"] < 0 for r in rows[start:stop]):
        raise ValueError("reference reversed in pulse")

    t = [r["t_ms"] for r in rows]
    err = [sign * (r["y_imu_mrad"] - final) for r in rows]
    peak = max(range(trig, len(rows)), key=err.__getitem__)
    overshoot = max(0, err[peak])
    trough = min(range(peak, len(rows)), key=err.__getitem__)
    rebound = max(0, -err[trough]) if overshoot else 0
    # A reversal can precede the largest overshoot, or never cross target.
    # Keep the peak and trough in chronological order, including at tick wrap.
    high = retreat_peak = retreat_trough = stop
    for i in range(stop + 1, len(err)):
        if err[i] > err[high]:
            high = i
        if err[high] - err[i] > err[retreat_peak] - err[retreat_trough]:
            retreat_peak, retreat_trough = high, i
    retreat = err[retreat_peak] - err[retreat_trough]
    arrival = next((i for i in range(stop, len(rows)) if err[i] >= 0), len(rows))
    lag_at = min(range(stop, max(stop + 1, arrival)), key=err.__getitem__)
    lag = max(0, -err[lag_at])
    steps = [(b - a) & MASK for a, b in zip(t, t[1:])]
    dt_errors = sum(dt != PERIOD for dt in steps)
    gaps = sum(((b["ht_fb_cnt"] - a["ht_fb_cnt"]) & MASK) != 1 for a, b in zip(rows, rows[1:]))
    faults = sum(bool(r["flags"] & (8 | 16)) for r in rows)
    bad_mode = sum(r["ht_mode"] != 0x1C for r in rows)
    valid = not (dt_errors or gaps or faults or bad_mode)
    # Require 300 ms of evidence AFTER entry and no later excursions.
    entry = 1 + max((i for i in range(stop, len(rows)) if abs(err[i]) > 5), default=stop - 1)
    observed = ((t[-1] - t[entry]) & MASK) if entry < len(rows) and not dt_errors else 0
    settled = valid and observed >= WINDOW
    tail = err[max(stop, len(rows) - WINDOW // PERIOD):]
    tail_ok = len(tail) == WINDOW // PERIOD and not dt_errors
    twist = [r["y_imu_mrad"] - r["y_mech_mrad"] for r in rows[start:]]
    result = dict(
        file=Path(path).name, valid=valid, discarded_rows=cut,
        start_ms=t[start], trigger_ms=t[trig], stop_ms=t[stop], end_ms=t[-1],
        ch0_milli=ch[start], start_clipped=clipped,
        direction=sign, delta_ref_mrad=delta, initial_error_mrad=origin["y_ref_mrad"] - origin["y_imu_mrad"],
        overshoot_mrad=overshoot, overshoot_pct=100 * overshoot / abs(delta),
        overshoot_ms=t[peak] if overshoot else None,
        rebound_mrad=rebound, rebound_ms=t[trough] if rebound else None,
        max_retreat_mrad=retreat, retreat_peak_ms=t[retreat_peak] if retreat else None,
        retreat_trough_ms=t[retreat_trough] if retreat else None,
        lag_mrad=lag, lag_ms=t[lag_at] if lag else None,
        stop_error_mrad=err[stop], end_error_mrad=err[-1],
        last_entry_ms=t[entry] if entry < len(rows) else None, observed_ms=observed,
        settled_at_ms=t[entry] if settled else None,
        settle_ms=((t[entry] - t[stop]) & MASK) if settled else None,
        tail_rms_mrad=math.sqrt(sum(e * e for e in tail) / len(tail)) if tail_ok else None,
        tail_pp_mrad=max(tail) - min(tail) if tail_ok else None,
        twist_pp_mrad=max(twist) - min(twist),
        sat_ticks=sum(bool(r["flags"] & 2) for r in rows),
        fault_ticks=faults, fb_gaps=gaps, dt_errors=dt_errors, bad_mode_ticks=bad_mode,
        max_fb_age_ms=max(r["fb_age_ms"] for r in rows), max_imu_age_ms=max(r["imu_age_ms"] for r in rows),
    )
    for field in ("jvel", "wrate", "vcmd"):
        key = "y_" + field
        at = max(range(start, len(rows)), key=lambda i: abs(rows[i][key]))
        result[f"peak_{field}_mrad_s"] = abs(rows[at][key])
        result[f"peak_{field}_ms"] = t[at]
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", type=Path, nargs="+")
    parser.add_argument("-o", "--output", type=Path, help="write a new CSV (default stdout)")
    args = parser.parse_args()
    results = []
    for path in args.paths:
        try:
            results.append(analyze(path))
        except (ValueError, OSError, csv.Error) as exc:
            print(f"{path}: {exc}", file=sys.stderr)
    if not results:
        parser.error("no single-pulse captures")
    out = args.output.open("x", newline="", encoding="utf-8") if args.output else sys.stdout
    try:
        writer = csv.DictWriter(out, fieldnames=list(results[0]))
        writer.writeheader()
        writer.writerows(results)
    finally:
        if args.output:
            out.close()


if __name__ == "__main__":
    main()
