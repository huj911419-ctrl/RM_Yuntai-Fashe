#!/usr/bin/env python3
"""Strict friction scope pages and sampled metrics. No serial or actuator access."""
import argparse
from collections import Counter
import csv
import io
import json
import math
from pathlib import Path
import re

FIELDS = {
    "scope": "schema available first next frozen manual pending trigger fault post armed",
    "scope_units": "rpm_scale raw_scale period_ms capacity feedback_timeout_ms command_timeout_ms max_step_ms",
    "fscope": "seq t sample revision gen age step fault active",
    "fscope_state": "seq request enabled online ready phase source epoch rearm",
    "fscope_w": "seq wheel rx target ref rpm out p i d iq temp flags",
    "fscope_rx": "seq wheel count reject ecd rpm_raw iq_raw dir",
    "scope_end": "start complete",
}
SIGNED = {"target", "ref", "rpm", "out", "p", "i", "d", "iq", "rpm_raw", "iq_raw", "dir"}


def fields(line, tag):
    tokens = line.split()
    if not tokens or tokens[0] != f"[{tag}]":
        raise ValueError("invalid scope prefix")
    values = {}
    for token in tokens[1:]:
        key, equal, value = token.partition("=")
        if not equal or key in values or not re.fullmatch("-?[0-9]+", value):
            raise ValueError("invalid/duplicate numeric scope field")
        number = int(value)
        if not (-(2**31) if key in SIGNED else 0) <= number <= (2**31-1 if key in SIGNED else 2**32-1):
            raise ValueError("scope field out of range")
        values[key] = number
    if set(values) != set(FIELDS[tag].split()):
        raise ValueError(f"incomplete {tag}")
    return values


def parse(text):
    rows, infos = [], []
    page, units, config = None, None, None
    last_seq, last_time = None, None
    for line in text.splitlines():
        if "[scope_missing]" in line or "[BUSY]" in line or "complete=0" in line:
            raise ValueError("missing/incomplete scope page")
        tag = line.split("]", 1)[0].lstrip("[")
        if tag not in FIELDS:
            continue
        f = fields(line, tag)
        if tag == "scope":
            if page is not None:
                raise ValueError("missing scope end")
            if f["schema"] not in (1, 2) or not f["available"] or not 1 <= f["first"] <= f["next"] <= 0xffffffff or f["next"]-f["first"] > 256 or f["post"] > 64:
                raise ValueError("invalid recorder metadata")
            if any(f[k] not in (0, 1) for k in ("available", "frozen", "manual", "pending", "armed")):
                raise ValueError("invalid recorder flags")
            if infos and f != infos[0]:
                raise ValueError("recorder changed/reset during export")
            infos.append(f)
            page, units = {}, None
        elif page is None:
            raise ValueError("scope row outside page")
        elif tag == "scope_units":
            if units is not None or (f["rpm_scale"], f["raw_scale"], f["period_ms"], f["capacity"]) != (1000, 1, 1, 256):
                raise ValueError("unsupported/duplicate units")
            if any(not 0 < f[k] < 2**31 for k in ("feedback_timeout_ms", "command_timeout_ms", "max_step_ms")):
                raise ValueError("invalid freshness bounds")
            if config is not None and config != f:
                raise ValueError("units/limits changed")
            config = units = f
        elif tag == "fscope":
            if f["seq"] in page or len(page) >= 2:
                raise ValueError("duplicate or oversized page")
            page[f["seq"]] = dict(f, wheels={}, rx={})
        elif tag == "fscope_state":
            if f["seq"] not in page or "state" in page[f["seq"]] or any(f[k] > 7 for k in ("request", "enabled", "online", "ready")) or f["rearm"] > 1 or f["source"] > 4 or f["phase"] > 5:
                raise ValueError("invalid state row")
            page[f["seq"]]["state"] = f
        elif tag == "fscope_w":
            if f["seq"] not in page or f["wheel"] not in (1, 2, 3) or f["wheel"] in page[f["seq"]]["wheels"] or f["flags"] > 31 or f["temp"] > 255 or not -32768 <= f["iq"] <= 32767:
                raise ValueError("invalid wheel row")
            page[f["seq"]]["wheels"][f["wheel"]] = f
        elif tag == "fscope_rx":
            if (infos[-1]["schema"] != 2 or f["seq"] not in page or f["wheel"] not in (1, 2, 3) or
                    f["wheel"] in page[f["seq"]]["rx"] or f["ecd"] > 8191 or f["dir"] not in (-1, 0, 1) or
                    any(not -32768 <= f[k] <= 32767 for k in ("rpm_raw", "iq_raw"))):
                raise ValueError("invalid raw feedback row")
            page[f["seq"]]["rx"][f["wheel"]] = f
        elif tag == "scope_end":
            if f["complete"] != 1 or units is None or (not f["start"] and page):
                raise ValueError("invalid end or missing units")
            if f["start"]:
                expected = list(range(f["start"], min(f["start"]+2, infos[-1]["next"])))
                if list(page) != expected or f["start"] < infos[-1]["first"]:
                    raise ValueError("missing/reordered requested samples")
            for seq, sample in page.items():
                if "state" not in sample or set(sample["wheels"]) != {1, 2, 3}:
                    raise ValueError("incomplete snapshot")
                if infos[-1]["schema"] == 2:
                    if set(sample["rx"]) != {1, 2, 3}:
                        raise ValueError("incomplete raw feedback snapshot")
                    for wheel, rx in sample["rx"].items():
                        w = sample["wheels"][wheel]
                        if w["flags"] & 1 and rx["dir"] == 0:
                            raise ValueError("valid feedback without direction")
                        if rows:
                            old, old_w = rows[-1]["rx"][wheel], rows[-1]["wheels"][wheel]
                            delta = (rx["count"]-old["count"]) & 0xffffffff
                            if delta >= 2**31 or ((rx["reject"]-old["reject"]) & 0xffffffff) >= 2**31:
                                raise ValueError("RX counter reset/reversal or ambiguous gap")
                            if rx["dir"] != old["dir"] or (old_w["flags"] & 1 and not w["flags"] & 1):
                                raise ValueError("feedback state reset during export")
                            if delta == 0 and (any(rx[k] != old[k] for k in ("ecd", "rpm_raw", "iq_raw")) or
                                               any(w[k] != old_w[k] for k in ("rx", "temp"))):
                                raise ValueError("feedback changed without a received frame")
                if last_seq is not None and seq != last_seq+1:
                    raise ValueError("noncontiguous or replayed export")
                dt = 0 if last_time is None else (sample["t"]-last_time) & 0xffffffff
                if dt >= 2**31:
                    raise ValueError("clock reversal")
                sample["elapsed_ms"] = (rows[-1]["elapsed_ms"] if rows else 0) + dt
                rows.append(sample)
                last_time, last_seq = sample["t"], seq
            page = None
    if page is not None or not infos or not config:
        raise ValueError("truncated or empty scope response")
    return rows, infos, config


def analyze(text, require_full=True):
    rows, infos, config = parse(text)
    info = infos[0]
    if require_full and (not info["frozen"] or len(rows) != info["next"]-info["first"] or
                         (rows and rows[0]["seq"] != info["first"])):
        raise ValueError("full frozen ring required")
    times = [rows[i]["elapsed_ms"]-rows[i-1]["elapsed_ms"] for i in range(1, len(rows))]
    results = []
    for wheel in (1, 2, 3):
        valid, rejected, rx_changes = [], Counter(), 0
        for row in rows:
            state, w = row["state"], row["wheels"][wheel]
            rx_changes += bool(w["flags"] & 4)
            reason = []
            if w["flags"] & 19 != 19: reason.append("invalid_or_clipped")
            if not state["enabled"] & (1 << (wheel-1)) or not state["request"] & (1 << (wheel-1)): reason.append("disabled")
            if not state["online"] & (1 << (wheel-1)) or ((row["t"]-w["rx"]) & 0xffffffff) > config["feedback_timeout_ms"]: reason.append("stale_feedback")
            if row["fault"] or row["active"] or state["rearm"]: reason.append("fault_or_rearm")
            if row["age"] > config["command_timeout_ms"] or row["step"] > config["max_step_ms"]: reason.append("control_timeout")
            if reason: rejected.update(reason)
            else: valid.append(w)
        errors = [(w["ref"]-w["rpm"])/1000 for w in valid]
        results.append({"wheel": wheel, "valid_samples": len(valid), "excluded_reasons": dict(rejected),
                        "feedback_timestamp_changes": rx_changes,
                        "tracking_rmse_rpm": math.sqrt(sum(e*e for e in errors)/len(errors)) if errors else None,
                        "peak_tracking_error_rpm": max(map(abs, errors)) if errors else None,
                        "saturated_sample_ratio": sum(bool(w["flags"] & 8) for w in valid)/len(valid) if valid else None})
        # Counters describe callbacks delivered to the driver, not all CAN bus traffic.
        # The first stored count is a baseline; never invent a pre-window delta.
        rx_result = None
        if info["schema"] == 2:
            deltas = [(rows[i]["rx"][wheel]["count"]-rows[i-1]["rx"][wheel]["count"]) & 0xffffffff
                      for i in range(1, len(rows))]
            rejects = [(rows[i]["rx"][wheel]["reject"]-rows[i-1]["rx"][wheel]["reject"]) & 0xffffffff
                       for i in range(1, len(rows))]
            fresh = [row for i, row in enumerate(rows) if row["wheels"][wheel]["flags"] & 1 and
                     (i == 0 or deltas[i-1] > 0)]
            differences = [row["rx"][wheel]["rpm_raw"]*row["rx"][wheel]["dir"] -
                           row["wheels"][wheel]["rpm"]/1000 for row in fresh
                           if row["wheels"][wheel]["flags"] & 19 == 19]
            rx_result = {"frames_between_snapshots": sum(deltas),
                         "rejected_frames_between_snapshots": sum(rejects),
                         "unretained_intermediate_frames": sum(max(0, d-1) for d in deltas),
                         "max_frames_per_interval": max(deltas) if deltas else None,
                         "raw_samples_retained": len(fresh),
                         "unchanged_intervals": deltas.count(0),
                         "raw_filtered_difference_rmse_rpm": math.sqrt(sum(d*d for d in differences)/len(differences)) if differences else None}
        results[-1]["rx_diagnostics"] = rx_result
    return {"schema": 1, "hardware_validated": False, "recorder": info, "limits": config,
            "samples": len(rows), "duration_ms": rows[-1]["elapsed_ms"] if rows else 0,
            "max_gap_ms": max(times) if times else None, "same_ms_intervals": times.count(0),
            "gaps_over_1ms": sum(t > 1 for t in times), "wheels": results,
            "fault_masks": dict(Counter(str(row["fault"]) for row in rows)),
            "revisions": sorted({row["revision"] for row in rows}),
            "note": "Task snapshots; schema 2 adds latest unfiltered feedback and modulo-2^32 callback counters. Intermediate raw frames are not retained; counters cannot measure upstream CAN loss. Timestamps have ms resolution. Ratios are per-sample, no physical performance acceptance."}


def csv_text(text):
    """Keep invalid rows and flags visible for plotting; never fill missing data."""
    rows, _, _ = parse(text)
    stream = io.StringIO(newline="")
    writer = csv.writer(stream)
    writer.writerow(["sequence", "sample_ms", "elapsed_ms", "revision", "source", "source_epoch",
                     "requested_mask", "enabled_mask", "online_mask", "fault", "wheel",
                     "feedback_ms", "flags", "target_rpm", "reference_rpm", "measured_rpm",
                     "output_raw", "p_raw", "i_raw", "d_raw", "feedback_current_raw", "temperature_C",
                     "rx_count", "rejected_count", "encoder", "unfiltered_physical_rpm", "unfiltered_current_raw", "direction"])
    for row in rows:
        state = row["state"]
        for wheel in (1, 2, 3):
            w = row["wheels"][wheel]
            rx = row["rx"].get(wheel, {})
            writer.writerow([row["seq"], row["t"], row["elapsed_ms"], row["revision"], state["source"], state["epoch"],
                             state["request"], state["enabled"], state["online"], row["fault"], wheel, w["rx"], w["flags"],
                             w["target"]/1000, w["ref"]/1000, w["rpm"]/1000, w["out"], w["p"], w["i"], w["d"], w["iq"], w["temp"],
                             *[rx.get(k, "") for k in ("count", "reject", "ecd", "rpm_raw", "iq_raw", "dir")]])
    return stream.getvalue()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("input", type=Path)
    p.add_argument("--output", required=True, type=Path)
    p.add_argument("--csv", type=Path, help="optional new CSV file with every sample and validity flags")
    a = p.parse_args()
    outputs = [a.output]+([a.csv] if a.csv else [])
    if any(path.exists() for path in outputs) or len({path.resolve() for path in [a.input]+outputs}) != len(outputs)+1:
        p.error("output files must be new and distinct from raw evidence")
    text = a.input.read_text(encoding="utf-8-sig")
    result = analyze(text)
    with a.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
    if a.csv:
        with a.csv.open("x", encoding="utf-8", newline="") as stream:
            stream.write(csv_text(text))


if __name__ == "__main__":
    main()
