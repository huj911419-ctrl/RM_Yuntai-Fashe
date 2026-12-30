#!/usr/bin/env python3
"""Offline 500 Hz YREC replay through both modes of yaw_velocity_cascade.c.

Example: python3 tools/gimbal/replay_yaw.py logs/gimbal_tune/*pair*.csv -o comparison.csv

Only the measured columns describe physical motion. Both simulations consume
the SAME recorded feedback, so command changes cannot predict new overshoot.
The reference acceleration is reconstructed from successive y_vref samples.
Slew area is the signed integral of (output - speed-clipped notch output)
along the direction of travel over the whole pulse including reconstructed
ramp ticks. Visible metrics exclude imputed samples. Reverse peak covers
release to zero reference speed, forward peak covers the first 100 ms
after that. Baseline RMS uses visible motion and hold samples only.
No device access or third-party Python packages.
"""
import argparse
import csv
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile

if __package__:
    from . import yaw_step_metrics as step
else:
    import yaw_step_metrics as step

HERE = Path(__file__).resolve().parent
MODULE = HERE.parents[1] / "module" / "yaw_velocity_cascade"
DT = step.PERIOD / 1000
KEYS = ("kp_m", "slew_m", "nf_m", "nzn_m", "nzd_m", "aff_m", "rtau_ms", "ki_m", "btau_ms")
NAMES = ("y_kp", "y_slew", "y_nf", "y_nzn", "y_nzd", "y_aff", "y_rtau", "y_ki", "y_btau")
# These specific decimal settings were confirmed in the DM-MC02 bench runs.
# An explicit '# GTUNE_SET,y_aff=0.014,...' overrides an ambiguous readback.
RESTORE = {("aff_m", 14), ("rtau_ms", 59), ("nzn_m", 259), ("nzd_m", 949)}


def build(dest):
    subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-I", str(MODULE), str(HERE / "replay_yaw.c"), str(MODULE / "yaw_velocity_cascade.c"),
                    "-lm", "-o", str(dest)], check=True)


def metadata(path):
    meta = {}
    with path.open(encoding="utf-8-sig") as stream:
        for line in stream:
            if not line.startswith("# "):
                continue
            tag, *parts = line[2:].strip().split(",")
            if tag in ("GTUNE_Y", "PULSE", "YREC_INFO", "GTUNE_SET"):
                if tag in meta:
                    raise ValueError(f"duplicate {tag}")
                meta[tag] = dict(p.split("=", 1) for p in parts)
    info, y, pulse = meta["YREC_INFO"], meta["GTUNE_Y"], meta["PULSE"]
    if any(int(info[k]) != int(y[k]) for k in ("kp_m", "slew_m", "bff")):
        raise ValueError("YREC and GTUNE disagree")
    cfg = {}
    for key, name in zip(KEYS, NAMES):
        raw = int(y[key])
        value = (raw + int((key, raw) in RESTORE)) / 1000
        cfg[name] = float(meta.get("GTUNE_SET", {}).get(name, value))
        if not -1e-6 <= cfg[name] * 1000 - raw <= 1.000001:
            raise ValueError(f"setting does not match {key}")
    cfg["y_bff"] = int(y["bff"])
    return cfg, int(info["acc_m"]), int(pulse["duration_ms"]), int(pulse["ch0"])


def samples(rows, missing, accel):
    # Seed both filters at rest. For long pulses the ring contains only
    # 254 ms before release. Back out the missing constant-acceleration
    # ramp with trapezoidal integration, holding initial observed pose.
    first = rows[0]
    delta = accel * DT
    if abs(first["y_vref"] - (missing + 1) * delta) > 1.01:
        raise ValueError("cannot reconstruct initial acceleration ramp")
    origin = first["y_ref_mrad"] - 0.5 * delta * DT * (missing + 1)**2
    yield origin, 0, 0, first["y_imu_mrad"], 0, first["y_mech_mrad"], 0, 0
    for k in range(1, missing + 1):
        yield (origin + 0.5 * delta * DT * k**2, k * delta, accel,
               first["y_imu_mrad"], 0, first["y_mech_mrad"], 0, 0)
    last = missing * delta
    for r in rows:
        v = r["y_vref"]
        yield (r["y_ref_mrad"], v, (v - last) / DT, r["y_imu_mrad"], r["y_wrate"],
               r["y_mech_mrad"], r["y_jvel"], max(r["fb_age_ms"], r["imu_age_ms"]))
        last = v


def command_metrics(data, sign, trigger, stop, visible):
    cmd, aff, residual, slew = zip(*data)
    return dict(peak_cmd_mrad_s=max(map(abs, cmd)),
                max_accel_ff_jump_mrad_s=max(abs(b - a) for a, b in zip(aff, aff[1:])),
                reverse_mrad_s=max(0, max(-sign * u for u in cmd[trigger:stop + 1])),
                repush_mrad_s=max(0, max(sign * u for u in cmd[stop:stop + 100 // step.PERIOD])),
                slew_ticks=int(sum(slew)),
                visible_slew_ticks=int(sum(slew[visible:])),
                visible_slew_area_mrad=sign * DT * sum(residual[visible:]),
                slew_area_mrad=sign * DT * sum(residual),
                abs_slew_area_mrad=DT * sum(map(abs, residual)))


def replay(path, binary, trace=None):
    m = step.analyze(path)
    if not m["valid"] or m["tail_rms_mrad"] is None:
        raise ValueError("invalid YREC timing, feedback, fault flags, mode or tail")
    cfg, accel, duration, ch = metadata(path)
    rows, trig = step._read(path)
    first = next(i for i in range(m["discarded_rows"], trig) if rows[i]["t_ms"] == m["start_ms"])
    rows = rows[first:]
    count, remainder = divmod(duration, step.PERIOD)
    missing = count - (trig - first)
    if (remainder or not 60 <= duration <= 600 or ch != m["ch0_milli"] or accel <= 0
            or missing < 0 or bool(missing) != m["start_clipped"] or (missing and first != 0)):
        raise ValueError("PULSE does not match capture")
    stop = 1 + count + ((m["stop_ms"] - m["trigger_ms"]) & step.MASK) // step.PERIOD
    lines = [" ".join(str(cfg[key]) for key in (*NAMES, "y_bff"))]
    for sample in samples(rows, missing, accel * m["direction"]):
        lines.append(" ".join(str(v / 1000) for v in sample))
    output = subprocess.check_output([str(binary)], input="\n".join(lines) + "\n", text=True)
    pairs = [list(map(float, line.split())) for line in output.splitlines()]
    if len(pairs) != len(lines) - 1 or any(len(p) != 8 or not all(map(math.isfinite, p)) for p in pairs):
        raise ValueError("invalid host response")
    rms = math.sqrt(sum((p[0] - r["y_vcmd"])**2 for p, r in zip(pairs[1 + missing:], rows)) / len(rows))
    result = dict(file=path.name, duration_ms=duration, ch0_milli=ch, dropped_prefix=m["discarded_rows"],
                  ramp_ticks_added=missing, **cfg,
                  baseline_cmd_rmse_mrad_s=rms)
    for key in ("start_ms", "trigger_ms", "stop_ms", "delta_ref_mrad", "overshoot_mrad", "overshoot_ms", "rebound_mrad",
                "max_retreat_mrad", "retreat_peak_ms", "retreat_trough_ms",
                "settle_ms", "tail_rms_mrad", "peak_wrate_mrad_s", "peak_jvel_mrad_s", "peak_vcmd_mrad_s", "sat_ticks"):
        result["measured_" + key] = m[key]
    for index, prefix in ((0, "original_"), (4, "shaped_")):
        metrics = command_metrics([p[index:index + 4] for p in pairs], m["direction"], 1 + count, stop, 1 + missing)
        result.update({prefix + k: v for k, v in metrics.items()})
    if trace is not None:
        for r, p in zip(rows, pairs[1 + missing:]):
            trace.append(dict(file=path.name, t_ms=r["t_ms"], measured_cmd=r["y_vcmd"],
                              original_cmd=p[0], shaped_cmd=p[4], original_accel_ff=p[1],
                              shaped_accel_ff=p[5], original_slew_error=p[2], shaped_slew_error=p[6]))
    return result


def write_csv(dest, records):
    out = dest.open("x", encoding="utf-8", newline="") if dest else sys.stdout
    try:
        writer = csv.DictWriter(out, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
    finally:
        if dest:
            out.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("paths", type=Path, nargs="+")
    parser.add_argument("-o", "--output", type=Path, help="create a CSV, default stdout")
    parser.add_argument("--trace", type=Path, help="create a visible-sample command CSV (mrad/s)")
    args = parser.parse_args()
    trace = [] if args.trace else None
    results = []
    with tempfile.TemporaryDirectory() as tmp:
        binary = Path(tmp) / "replay_yaw"
        build(binary)
        for path in args.paths:
            try:
                results.append(replay(path, binary, trace))
            except (ValueError, KeyError, OSError, csv.Error, subprocess.CalledProcessError) as err:
                parser.error(f"{path}: {err}")
    write_csv(args.output, results)
    if args.trace:
        write_csv(args.trace, trace)


if __name__ == "__main__":
    main()
