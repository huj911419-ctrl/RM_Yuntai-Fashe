#!/usr/bin/env python3
"""Analyze explicit SI gimbal logs; never infer hardware validation from a CSV."""
import argparse
import csv
import json
import math
import statistics
from pathlib import Path

REQUIRED = ("time_s", "axis", "target_rad", "reference_rad", "measured_rad",
            "target_rate_rad_s", "measured_rate_rad_s", "torque_nm", "saturated",
            "temperature_c", "fault", "enabled")


def analyze(path, kind, phase=None, step=None, tolerance=0.01):
    if kind not in ("simulation", "hardware"):
        raise ValueError("kind must be explicitly simulation or hardware")
    groups = {}
    previous_time = {}
    with Path(path).open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if not set(REQUIRED).issubset(reader.fieldnames or []):
            raise ValueError("missing required SI columns")
        for line, raw in enumerate(reader, 2):
            row = {key: float(raw[key]) for key in REQUIRED}
            if not all(math.isfinite(v) for v in row.values()):
                raise ValueError(f"line {line}: non-finite data")
            axis = row["axis"]
            if axis not in (0, 1) or row["enabled"] not in (0, 1) or row["saturated"] not in (0, 1):
                raise ValueError(f"line {line}: invalid axis/boolean")
            if row["fault"] < 0 or not row["fault"].is_integer():
                raise ValueError(f"line {line}: invalid fault mask")
            if axis in previous_time and row["time_s"] <= previous_time[axis]:
                raise ValueError(f"line {line}: time must increase per axis")
            previous_time[axis] = row["time_s"]
            for key in ("control_interval_ms", "feedback_sequence", "integral_nm", "gravity_nm"):
                if raw.get(key, ""):
                    value = float(raw[key])
                    if not math.isfinite(value) or (key in ("control_interval_ms", "feedback_sequence") and value < 0):
                        raise ValueError(f"line {line}: invalid {key}")
                    if key == "feedback_sequence" and (not value.is_integer() or value > 0xFFFFFFFF):
                        raise ValueError(f"line {line}: invalid sequence")
                    row[key] = value
            if phase is None or raw.get("phase") == phase:
                groups.setdefault(int(axis), []).append(row)
    if not groups:
        raise ValueError("no samples match the selection")
    report = {"kind": kind, "source": str(Path(path)), "phase": phase,
              "validation": "synthetic model only" if kind == "simulation" else "user-labelled hardware log; setup not independently verified",
              "axes": {}}
    for axis, rows in groups.items():
        active = [r for r in rows if r["enabled"]]
        errors = [r["target_rad"] - r["measured_rad"] for r in active]
        reference_errors = [r["reference_rad"] - r["measured_rad"] for r in active]
        rate_errors = [r["target_rate_rad_s"] - r["measured_rate_rad_s"] for r in active]
        if not all(math.isfinite(value) for value in errors + reference_errors + rate_errors):
            raise ValueError("non-finite error after subtraction")
        intervals = [r["control_interval_ms"] for r in rows if "control_interval_ms" in r]
        periods = [b["time_s"] - a["time_s"] for a, b in zip(rows, rows[1:])]
        faults = sum(bool(r["fault"]) and (i == 0 or not rows[i - 1]["fault"]) for i, r in enumerate(rows))
        sequences = [int(r["feedback_sequence"]) for r in rows if "feedback_sequence" in r]
        drops = 0
        for before, after in zip(sequences, sequences[1:]):
            delta = (after - before) & 0xFFFFFFFF
            if delta >= 0x80000000:
                raise ValueError("feedback sequence moved backwards; split sessions")
            drops += max(0, delta - 1)
        def rmse(values):
            if not values:
                return None
            scale = max(map(abs, values))
            return scale * math.sqrt(statistics.mean((v / scale) ** 2 for v in values)) if scale else 0.0
        integrals = [r["integral_nm"] for r in active if "integral_nm" in r]
        result = {
            "samples": len(rows), "enabled_samples": len(active),
            "target_rmse_rad": rmse(errors), "reference_rmse_rad": rmse(reference_errors),
            "target_peak_error_rad": max(map(abs, errors), default=None),
            "rate_rmse_rad_s": rmse(rate_errors),
            "saturation_ratio": statistics.mean(r["saturated"] for r in active) if active else None,
            "integral_rmse_nm": rmse(integrals) if len(integrals) == len(active) else None,
            "peak_torque_nm": max(abs(r["torque_nm"]) for r in rows),
            "maximum_temperature_c": max(r["temperature_c"] for r in rows),
            "fault_episodes": faults,
            "control_interval_std_ms": statistics.pstdev(intervals) if len(intervals) == len(rows) else None,
            "control_interval_max_ms": max(intervals) if len(intervals) == len(rows) else None,
            "log_interval_mean_ms": statistics.mean(periods) * 1000 if periods else None,
            "feedback_sequence_gaps": drops if len(sequences) == len(rows) else None,
            "latency_s": None, "settling_s": None, "overshoot_rad": None,
        }
        if step is not None:
            at, initial, target = step
            if not all(math.isfinite(v) for v in step) or initial == target or not math.isfinite(tolerance) or tolerance <= 0:
                raise ValueError("step needs finite time, distinct initial/target and positive tolerance")
            samples = [r for r in active if r["time_s"] >= at]
            direction = math.copysign(1.0, target - initial)
            if samples:
                result["overshoot_rad"] = max(0, max(direction * (r["measured_rad"] - target) for r in samples))
                crossings = [r["time_s"] - at for r in samples if direction * (r["measured_rad"] - initial) >= abs(target - initial) * 0.1]
                result["latency_s"] = crossings[0] if crossings else None
                last_out = max((i for i, r in enumerate(samples) if abs(r["measured_rad"] - target) > tolerance), default=-1)
                if last_out + 1 < len(samples):
                    result["settling_s"] = samples[last_out + 1]["time_s"] - at
                result["settling_observation_end_s"] = samples[-1]["time_s"] - at
                result["step_tolerance_rad"] = tolerance
        report["axes"][str(axis)] = result
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--kind", required=True, choices=("simulation", "hardware"))
    parser.add_argument("--phase", choices=("off", "manual", "auto"))
    parser.add_argument("--step", nargs=3, type=float, metavar=("TIME", "INITIAL", "TARGET"))
    parser.add_argument("--tolerance", type=float, default=0.01)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    try:
        report = analyze(args.csv, args.kind, args.phase, args.step, args.tolerance)
    except (ValueError, OSError, KeyError) as error:
        parser.error(str(error))
    rendered = json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output:
        args.output.write_text(rendered, encoding="utf-8")
    else:
        print(rendered, end="")


if __name__ == "__main__":
    main()
