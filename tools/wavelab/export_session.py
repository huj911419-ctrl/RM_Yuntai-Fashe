#!/usr/bin/env python3
"""Convert complete frozen MCU records into WaveLab experiments, without device IO.

The source is preserved byte-for-byte. Invalid points and time/configuration
boundaries end analysis segments; excluded rows remain in the source and report.
No interpolation, parameter estimation, hardware validation or output occurs.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path
import re
import sys

TOOLS = Path(__file__).resolve().parents[1]
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))
from friction.scope import analyze as analyze_scope, parse as parse_scope
from gimbal.recording import parse as parse_records


def _json(path, value):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


def _gimbal(text):
    """Add full frozen-ring/page checks to the existing recorder parser."""
    keys = set("schema first next overwritten frozen trigger fault period_ms post".split())
    page = None
    info = None
    for line in text.splitlines():
        if not line.startswith(("[record]", "[rec]", "[rec_axis]", "[record_end]")):
            continue
        tag, *tokens = line.split()
        fields = {}
        for token in tokens:
            key, equal, value = token.partition("=")
            if not equal or key in fields or re.fullmatch(r"-?[0-9]+", value) is None:
                raise ValueError("malformed recorder field")
            fields[key] = int(value)
        signed = {"target", "measured", "rate_ref", "rate", "torque", "integral"} if tag == "[rec_axis]" else set()
        if any(not (-(2**31) if key in signed else 0) <= value <= (2**31 - 1 if key in signed else 0xffffffff)
               for key, value in fields.items()):
            raise ValueError("recorder field out of range")
        if tag == "[record]":
            if page is not None or set(fields) not in (keys, keys | {"armed"}):
                raise ValueError("incomplete/overlapping recorder metadata")
            if (any(not 0 <= v <= 0xffffffff for v in fields.values()) or
                    fields["schema"] != 1 or fields["frozen"] != 1 or fields["post"] != 0 or
                    fields["period_ms"] != 10 or fields.get("armed", 0) not in (0, 1) or
                    not 1 <= fields["first"] <= fields["next"] <= 0xffffffff or
                    fields["next"] - fields["first"] > 256):
                raise ValueError("complete frozen schema-1 gimbal ring required")
            if info is not None and fields != info:
                raise ValueError("recorder metadata changed during export")
            info, page = fields, []
        elif tag == "[rec]":
            if page is None:
                raise ValueError("sample outside page")
            page.append(fields.get("seq"))
        elif tag == "[record_end]":
            if page is None or set(fields) != {"start", "complete"} or fields["complete"] != 1:
                raise ValueError("invalid recorder completion")
            start = fields["start"]
            if start == 0:
                if page:
                    raise ValueError("metadata query contains samples")
            elif (start < info["first"] or start >= info["next"] or
                  page != list(range(start, min(start + 4, info["next"])))):
                raise ValueError("incomplete/reordered recorder page")
            page = None
    rows, infos = parse_records(text)
    if page is not None or info is None:
        raise ValueError("truncated recorder export")
    if [row["seq"] for row in rows] != list(range(info["first"], info["next"])):
        raise ValueError("full frozen gimbal ring required; missing/replayed samples")
    return rows, infos


def _friction_valid(row, wheel, limits):
    state, data = row["state"], row["wheels"][wheel]
    mask = 1 << (wheel - 1)
    reasons = []
    if data["flags"] & 19 != 19:
        reasons.append("invalid_nonfinite_or_clipped")
    if not state["enabled"] & mask or not state["request"] & mask:
        reasons.append("disabled_or_not_requested")
    if not state["online"] & mask or ((row["t"] - data["rx"]) & 0xffffffff) > limits["feedback_timeout_ms"]:
        reasons.append("stale_feedback")
    if row["fault"] or row["active"] or state["rearm"]:
        reasons.append("fault_or_rearm")
    if row["age"] > limits["command_timeout_ms"] or not 0 < row["step"] <= limits["max_step_ms"]:
        reasons.append("control_timeout_or_zero_step")
    return reasons


def _friction_values(row, wheel):
    data, state = row["wheels"][wheel], row["state"]
    values = {"elapsed_ms": row["elapsed_ms"], "sequence": row["seq"], "sample_ms": row["t"],
              "revision": row["revision"], "source": state["source"], "source_epoch": state["epoch"],
              "target": data["target"] / 1000, "ref": data["ref"] / 1000,
              "feedback": data["rpm"] / 1000, "output": data["out"],
              "p_term": data["p"], "i_term": data["i"], "d_term": data["d"],
              "feedback_current": data["iq"], "temperature": data["temp"],
              "feedback_age_ms": (row["t"] - data["rx"]) & 0xffffffff,
              "saturated": int(bool(data["flags"] & 8)), "flags": data["flags"]}
    raw = row["rx"].get(wheel)
    if raw:
        values.update(unfiltered_physical_rpm=raw["rpm_raw"],
                      unfiltered_logical_rpm=raw["rpm_raw"] * raw["dir"],
                      unfiltered_current=raw["iq_raw"], rx_count=raw["count"],
                      rejected_count=raw["reject"], encoder=raw["ecd"], direction=raw["dir"])
    return values


def _gimbal_values(row, axis):
    data = row["axes"][axis]
    return {"elapsed_ms": row["elapsed_ms"], "sequence": row["seq"], "sample_ms": row["t"],
            "reference_id": row["ref"], "mode": row["mode"],
            "position_ref": data["target"], "position": data["measured"],
            "velocity_ref": data["rate_ref"], "velocity": data["rate"],
            "control_output": data["torque"], "integral": data["integral"],
            "saturated": data["sat"], "flags": row["flags"]}


def _manifest(kind, channel, number, values, provenance, info, period, start_row):
    friction = kind == "friction"
    units = ({"target": "rpm", "ref": "rpm", "feedback": "rpm", "output": "C620_raw",
              "p_term": "C620_raw", "i_term": "C620_raw", "d_term": "C620_raw",
              "feedback_current": "C620_raw", "temperature": "degC",
              "unfiltered_physical_rpm": "rpm", "unfiltered_logical_rpm": "rpm",
              "unfiltered_current": "C620_raw", "direction": "1"} if friction else
             {"position_ref": "rad", "position": "rad", "velocity_ref": "rad/s", "velocity": "rad/s",
              "control_output": "N*m", "integral": "N*m"})
    units.update(sample_ms="ms", feedback_age_ms="ms", saturated="1")
    missing = ["Actual applied gains, output limits and firmware identity are absent from this recorder format.",
               "Power supply, physical mounting, transmission and measured operating conditions are unverified.",
               "Recorder sampling period is not the controller execution period."]
    if not friction:
        missing.append("velocity_ref is the trajectory derivative, NOT the actual inner-loop target rate; inner target/filtered rate are absent.")
    signals = {key: {"column": key, "unit": units.get(key, "count")} for key in values if key != "elapsed_ms"}
    if not friction:
        signals["velocity_ref"]["description"] = "Trajectory derivative; not servo inner-loop setpoint."
        signals["control_output"]["description"] = "Requested joint torque, not measured torque."
    else:
        signals["ref"]["description"] = "Ramped rotor speed reference; PID error in firmware is (ref-feedback)*6 deg/s."
        signals["output"]["description"] = "Direction-normalized controller command in C620 raw units, not amperes."
    return {"schema_version": "1.0", "name": f"{channel}-segment-{number:03d}",
            "profile": "pid" if friction else "motion",
            "data": {"file": "samples.csv", "time_column": "elapsed_ms", "time_unit": "ms"},
            "signals": signals, "loops": [], "parameters": {}, "limits": {},
            "metadata": {**provenance, "mechanism": kind, "channel": channel,
                         "conditions": "unknown", "firmware": "unknown",
                         "actual_parameter_snapshot": "unknown", "missing_configuration": missing,
                         "expected_period_s": period / 1000, "time_basis": "unwrapped_device_sample_ms_relative_to_source_start",
                         "timestamp_resolution_s": 0.001, "sequence_modulus": 4294967296,
                         "sequence_continuous": True, "recorder": info,
                         "first_sequence": start_row["seq"], "parameter_revision": start_row.get("revision"),
                         "sample_alignment": "latest input snapshot followed by controller calculation; not simultaneous physical sampling",
                         "limitations": ["No interpolation; only valid contiguous runs of at least three samples are exported.",
                                         "Saturation is retained; sample ratios are not exact time fractions.",
                                         "The source file and conversion report preserve excluded points and segment boundaries.",
                                         "No hardware acceptance or autonomous tuning permission is asserted."]}}


def export_session(kind: str, source: Path, output: Path, synthetic: bool) -> list[Path]:
    """Export frozen friction/gimbal records; return WaveLab manifest paths.

    ``synthetic`` is required: True declares fixtures/simulations; False declares
    an externally supplied device record whose physical provenance is unverified.
    A valid frozen record with no >=3-point healthy segment returns an empty list
    while retaining the raw evidence and rejection report.
    """
    if kind not in ("friction", "gimbal") or not isinstance(synthetic, bool):
        raise ValueError("kind must be friction/gimbal and synthetic must be explicitly bool")
    source, output = Path(source), Path(output)
    if output.exists() or output.is_symlink():
        raise FileExistsError("output directory must be new; raw evidence is never overwritten")
    raw = source.read_bytes()
    text = raw.decode("utf-8-sig")
    if kind == "friction":
        analyze_scope(text)  # Requires complete, frozen, internally consistent ring.
        rows, infos, limits = parse_scope(text)
        if infos[0]["pending"]:
            raise ValueError("scope freeze is still pending")
        channels, period = [(f"F{i}", i) for i in (1, 2, 3)], limits["period_ms"]
    else:
        rows, infos = _gimbal(text)
        channels, period = [("yaw", 0), ("pitch", 1)], infos[0]["period_ms"]
    provenance = {"synthetic": synthetic, "hardware_validated": False,
                  "source_origin": "declared_synthetic" if synthetic else "declared_device_record_unverified",
                  "source_name": source.name, "source_sha256": hashlib.sha256(raw).hexdigest(),
                  "converter": "fashejigou-wavelab-recorder/1.0"}
    output.mkdir(parents=True, exist_ok=False)
    (output / "source.txt").write_bytes(raw)
    report = {"schema": 1, **provenance, "kind": kind, "source_samples": len(rows),
              "raw_file": "source.txt", "sessions": [], "excluded": [], "boundaries": [], "short_segments": []}
    paths = []
    for channel, index in channels:
        pending, key, previous = [], None, None
        segment_count = 0

        def finish():
            nonlocal segment_count
            if not pending:
                return
            if len(pending) < 3:
                report["short_segments"].append({"channel": channel, "sequences": [row["seq"] for row in pending],
                                                  "reason": "WaveLab requires at least three points"})
                pending.clear()
                return
            segment_count += 1
            directory = output / f"{channel}-{segment_count:03d}"
            directory.mkdir()
            values = [(_friction_values(row, index) if kind == "friction" else _gimbal_values(row, index)) for row in pending]
            with (directory / "samples.csv").open("x", encoding="utf-8", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=list(values[0]))
                writer.writeheader()
                writer.writerows(values)
            manifest = _manifest(kind, channel, segment_count, values[0], provenance, infos[0], period, pending[0])
            path = directory / "manifest.json"
            _json(path, manifest)
            paths.append(path)
            report["sessions"].append({"manifest": str(path.relative_to(output)), "channel": channel,
                                       "first_sequence": pending[0]["seq"], "last_sequence": pending[-1]["seq"],
                                       "samples": len(pending)})
            pending.clear()

        for row in rows:
            if kind == "friction":
                reasons = _friction_valid(row, index, limits)
                state = row["state"]
                current_key = (row["revision"], state["source"], state["epoch"], state["request"], state["enabled"])
            else:
                reasons = []
                if row["flags"] != 7:
                    reasons.append("invalid_nonfinite_or_clipped")
                if row["fault"]:
                    reasons.append("fault")
                if row["mode"] == 0:
                    reasons.append("off_mode")
                if not row["enabled"] & (1 << index) or not row["running"] & (1 << index):
                    reasons.append("disabled_or_not_running")
                current_key = (row["ref"], row["mode"], row["enabled"], row["running"])
            boundaries = []
            if previous is not None:
                dt = row["elapsed_ms"] - previous["elapsed_ms"]
                if not 0 < dt <= period:
                    boundaries.append("nonincreasing_time_or_sampling_gap")
                if row["seq"] != previous["seq"] + 1:
                    boundaries.append("sequence_gap")
                if current_key != key:
                    boundaries.append("configuration_source_or_mode_changed")
            if boundaries:
                finish()
                report["boundaries"].append({"channel": channel, "sequence": row["seq"], "reasons": boundaries})
            if reasons:
                finish()
                report["excluded"].append({"channel": channel, "sequence": row["seq"], "reasons": reasons})
            else:
                pending.append(row)
            previous, key = row, current_key
        finish()
    _json(output / "conversion.json", report)
    return paths


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kind", required=True, choices=("friction", "gimbal"))
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    origin = parser.add_mutually_exclusive_group(required=True)
    origin.add_argument("--synthetic", action="store_true", help="explicitly declare simulation/test data")
    origin.add_argument("--recorded", action="store_true", help="declare a device record; physical provenance remains unverified")
    args = parser.parse_args()
    try:
        paths = export_session(args.kind, args.input, args.output, args.synthetic)
    except (ValueError, OSError) as error:
        parser.exit(2, str(error) + "\n")
    for path in paths:
        print(path)
    if not paths:
        print("No valid three-point segments; preserved source and conversion.json.", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
