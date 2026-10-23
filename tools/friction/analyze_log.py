#!/usr/bin/env python3
"""Analyze saved schema=1 friction USB text. File-only; never opens a device."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import re
import statistics

SCHEMA = {
    "FS": "seq,emit_ms,sample_ms,sample_id,age_ms,fresh,cmd_age_ms,step_ms,fault,active_fault,request_mask,enabled_mask,online_mask,ready_mask,all_ready,phase,revision,tune_seq,cmd_gen,rearm",
    "FM": "seq,owner_now,owner_epoch,owner_off,init_ok,cmd_received_now,pending_mask_now,tune_pending_now,profile_pending_now",
    "FT": "seq,calls,interval_ms,max_interval_ms,over_limit,same_ms",
    "FW": "seq,wheel,en,valid,fb_age_ms,temp_C,target_mrpm,ref_mrpm,actual_mrpm,track_mrpm,final_mrpm,out_raw,iq_raw,iq_logical_raw,P_raw,I_raw,D_raw,sat,finite,clip",
    "FE": "seq,complete,skipped_reports,dropped_lines,busy_polls,emit_gap_ms",
}
UNITS = "FRUNITS,speed_mrpm/1000=motor_rotor_rpm,current_and_PID=raw_C620_units,kp_u/1e6=kp,ki_u/1e6=ki,kd_n/1e9=kd,PID_error_deg_s=6*track_rpm,PID_dt=seconds"
SIGNED = {"target_mrpm", "ref_mrpm", "actual_mrpm", "track_mrpm", "final_mrpm",
          "out_raw", "iq_raw", "iq_logical_raw", "P_raw", "I_raw", "D_raw"}
FLAGS = {"fresh", "all_ready", "rearm", "owner_off", "init_ok", "cmd_received_now",
         "tune_pending_now", "profile_pending_now", "en", "valid", "sat", "finite", "clip", "complete"}
MASKS = {"request_mask", "enabled_mask", "online_mask", "ready_mask", "pending_mask_now"}


def integer(value, signed=False):
    if not re.fullmatch(r"-?[0-9]+", value):
        raise ValueError(f"invalid integer {value!r}")
    number = int(value)
    if not (-(2**31) if signed else 0) <= number <= (2**31-1 if signed else 2**32-1):
        raise ValueError("integer outside wire range")
    return number


def keys(parts):
    result = {}
    for part in parts:
        key, sep, value = part.partition("=")
        if not sep or key in result or not key:
            raise ValueError("missing or duplicate metadata key")
        result[key] = value
    return result


def delta(new, old):
    return (new-old) & 0xffffffff


def row(kind, values):
    fields = SCHEMA[kind].split(",")
    if len(fields) != len(values):
        raise ValueError(f"{kind}: wrong field count")
    parsed = {}
    for field, value in zip(fields, values):
        if field == "owner_now":
            if value not in ("USB", "REMOTE", "RTT", "VOFA", "NONE", "UNKNOWN"):
                raise ValueError("unsupported control source")
            parsed[field] = value
            continue
        parsed[field] = integer(value, field in SIGNED)
        if field in FLAGS and parsed[field] not in (0, 1):
            raise ValueError(f"invalid flag {field}")
        if field in MASKS and parsed[field] > 7:
            raise ValueError(f"invalid mask {field}")
    return parsed


def metadata(lines):
    meta, end = keys(lines[0].split(",")[1:]), keys(lines[-1].split(",")[1:])
    if meta.get("schema") != "1" or meta.get("profile") != "friction_bench":
        raise ValueError("unsupported firmware profile/schema")
    if end.get("complete") != "1" or end.get("revision") != meta.get("revision"):
        raise ValueError("incomplete or mismatched metadata")
    for name in ("session", "revision", "emit_ms", "period_ms"):
        meta[name] = integer(meta[name])
    if not 20 <= meta["period_ms"] <= 1000:
        raise ValueError("unsupported log period")
    schema, pid, unique = {}, {}, {}
    for line in lines[1:-1]:
        parts = line.split(",")
        if parts[0] == "FRSCHEMA" and parts[1] in SCHEMA:
            name = parts[1]
            if name in schema or ",".join(parts[2:]).split(";")[0] != SCHEMA[name]:
                raise ValueError("duplicate or unsupported FRSCHEMA")
            schema[name] = SCHEMA[name]
        elif parts[0] == "FRPID":
            item = keys(parts[1:])
            if set(item) != {"wheel", "can", "id", "dir", "kp_u", "ki_u", "kd_n",
                             "limit_raw", "ceiling_raw", "configured"}:
                raise ValueError("incomplete PID configuration")
            item = {name: integer(value, name == "dir") for name, value in item.items()}
            wheel = item["wheel"]
            if wheel not in (1, 2, 3) or wheel in pid or item["dir"] not in (-1, 1):
                raise ValueError("duplicate or invalid FRPID wheel")
            if item["limit_raw"] <= 0 or item["limit_raw"] > item["ceiling_raw"] or item["configured"] not in (0, 1):
                raise ValueError("invalid PID limit")
            pid[wheel] = item
        elif parts[0] in ("FRUNITS", "FRCTRL", "FRLIMIT", "FRREADY"):
            if parts[0] in unique:
                raise ValueError("duplicate configuration line")
            unique[parts[0]] = line
    if set(schema) != set(SCHEMA) or set(pid) != {1, 2, 3} or unique.get("FRUNITS") != UNITS:
        raise ValueError("missing schema, wheel configuration or supported units")
    control = keys(unique["FRCTRL"].split(",")[1:])
    if control != {"policy": "speed_pid_conditional_v1", "continuous": "1",
                   "anti_windup": "conditional", "output": "current_raw"}:
        raise ValueError("unsupported controller policy")
    limits = {k: integer(v) for k, v in keys(unique["FRLIMIT"].split(",")[1:]).items()}
    ready = {k: integer(v) for k, v in keys(unique["FRREADY"].split(",")[1:]).items()}
    for key in ("cmd_timeout_ms", "fb_timeout_ms", "max_step_ms"):
        if not 0 < limits[key] < 0x80000000:
            raise ValueError("invalid freshness limit")
    for key in ("ref_tol_mrpm", "enter_abs_mrpm", "enter_rel_ppm", "dwell_ms"):
        if ready[key] >= 0x80000000:
            raise ValueError("invalid readiness threshold")
    stable = {"session": meta["session"], "revision": meta["revision"], "build": meta["build"],
              "pid": pid, "limits": limits, "ready": ready, "control": control}
    return {**stable, "period_ms": meta["period_ms"],
            "signature": hashlib.sha256(json.dumps(stable, sort_keys=True).encode()).hexdigest()}


def parse(text):
    """Salvage complete independent frames, but record every detected loss."""
    frames, errors, configs = [], [], []
    header, config, frame = None, None, None
    discontinuity = False
    def issue(line, message):
        nonlocal discontinuity
        errors.append({"line": line, "message": message})
        discontinuity = True
    for number, raw in enumerate(text.splitlines(), 1):
        line = raw.strip()
        parts = line.split(",")
        kind = parts[0]
        if kind == "FRMETA":
            if header is not None:
                issue(number, "unfinished metadata replaced")
            if frame is not None:
                issue(number, "unfinished frame before metadata")
            header, config, frame = [line], None, None
            continue
        if header is not None:
            header.append(line)
            if kind == "FRMETA_END":
                try:
                    config = metadata(header)
                    configs.append(config)
                except (ValueError, KeyError, IndexError) as error:
                    issue(number, f"metadata: {error}")
                header = None
            elif kind in SCHEMA:
                issue(number, "metadata end missing")
                header = None  # Reprocess data below; config remains invalid.
            else:
                continue
        if kind not in SCHEMA:
            continue
        try:
            values = row(kind, parts[1:])
            if kind == "FS":
                if frame is not None:
                    issue(number, "unfinished frame replaced")
                frame = {"FS": values, "FW": {}, "metadata": config, "line": number}
            elif frame is None:
                raise ValueError(f"orphan {kind}")
            elif values["seq"] != frame["FS"]["seq"]:
                raise ValueError(f"mismatched {kind} sequence")
            elif kind == "FW":
                if values["wheel"] not in (1, 2, 3) or values["wheel"] in frame["FW"]:
                    raise ValueError("duplicate or invalid wheel")
                frame["FW"][values["wheel"]] = values
            elif kind in frame:
                raise ValueError(f"duplicate {kind}")
            else:
                frame[kind] = values
            if kind == "FE":
                if not {"FM", "FT"} <= frame.keys() or set(frame["FW"]) != {1, 2, 3} or not values["complete"]:
                    raise ValueError("incomplete frame")
                if config is None or frame["FS"]["revision"] != config["revision"]:
                    raise ValueError("no matching complete metadata")
                fs = frame["FS"]
                if delta(fs["emit_ms"], fs["sample_ms"]) != fs["age_ms"]:
                    raise ValueError("inconsistent snapshot timestamp")
                for wheel, fw in frame["FW"].items():
                    if fw["en"] != bool(fs["enabled_mask"] & (1 << (wheel-1))):
                        raise ValueError("inconsistent enable mask")
                    if fw["finite"] and not fw["clip"]:
                        for target, error in (("ref_mrpm", "track_mrpm"), ("target_mrpm", "final_mrpm")):
                            if abs(fw[target]-fw["actual_mrpm"]-fw[error]) > 2:
                                raise ValueError("inconsistent scaled error")
                frame["discontinuity"] = discontinuity
                frames.append(frame)
                discontinuity = False
                frame = None
        except (ValueError, KeyError) as error:
            issue(number, str(error))
            frame = None
    if header is not None or frame is not None:
        issue(len(text.splitlines()), "truncated final metadata/frame")
    return frames, errors, configs


def metrics(records, wheel, config):
    usable, rejected = [], Counter()
    limit, ready = config["limits"], config["ready"]
    for elapsed, frame in records:
        fs, fw = frame["FS"], frame["FW"][wheel]
        reasons = []
        if not fs["fresh"] or fs["age_ms"] > limit["max_step_ms"]:
            reasons.append("stale_snapshot")
        if fs["fault"] or fs["active_fault"] or fs["rearm"]:
            reasons.append("fault_or_rearm")
        if not frame["FM"]["init_ok"] or not config["pid"][wheel]["configured"]:
            reasons.append("unconfigured")
        if not fw["en"] or not (fs["request_mask"] & (1 << (wheel-1))):
            reasons.append("disabled")
        if not fw["valid"] or not (fs["online_mask"] & (1 << (wheel-1))) or fw["fb_age_ms"] > limit["fb_timeout_ms"]:
            reasons.append("feedback_unavailable")
        if not fw["finite"] or fw["clip"]:
            reasons.append("invalid_numeric")
        if fs["cmd_age_ms"] > limit["cmd_timeout_ms"] or fs["step_ms"] > limit["max_step_ms"]:
            reasons.append("control_timeout")
        if reasons:
            rejected.update(reasons)
            continue
        usable.append((elapsed, fw))
    steady = [(t, w) for t, w in usable if abs(w["target_mrpm"]-w["ref_mrpm"]) <= ready["ref_tol_mrpm"]]
    track = [w["track_mrpm"]/1000 for _, w in usable]
    final = [w["final_mrpm"]/1000 for _, w in steady]
    steady_rpm = [w["actual_mrpm"]/1000 for _, w in steady]
    band = lambda w: max(ready["enter_abs_mrpm"], abs(w["target_mrpm"])*ready["enter_rel_ppm"]/1e6)
    settlement = None
    # Only a contiguous, entirely usable, ref-arrived suffix can support a dwell.
    if len(usable) == len(records) and steady:
        start = next(i for i, (_, w) in enumerate(usable) if abs(w["target_mrpm"]-w["ref_mrpm"]) <= ready["ref_tol_mrpm"])
        tail = usable[start:]
        if all(abs(w["target_mrpm"]-w["ref_mrpm"]) <= ready["ref_tol_mrpm"] for _, w in tail):
            last_bad = max((i for i, (_, w) in enumerate(tail) if abs(w["final_mrpm"]) > band(w)), default=-1)
            good = tail[last_bad+1:]
            if good and good[-1][0]-good[0][0] >= max(200, ready["dwell_ms"]):
                settlement = good[0][0]-tail[0][0]
    return {
        "wheel": wheel, "usable_samples": len(usable), "rejected_reasons": dict(rejected),
        "tracking_rmse_rpm": math.sqrt(statistics.mean(x*x for x in track)) if track else None,
        "tracking_peak_abs_rpm": max(map(abs, track)) if track else None,
        "saturated_sample_ratio": sum(w["sat"] for _, w in usable)/len(usable) if usable else None,
        "output_peak_abs_raw": max(abs(w["out_raw"]) for _, w in usable) if usable else None,
        "temperature_min_C": min(w["temp_C"] for _, w in usable) if usable else None,
        "temperature_max_C": max(w["temp_C"] for _, w in usable) if usable else None,
        "steady_samples": len(steady),
        "steady_mean_error_rpm": statistics.mean(final) if final else None,
        "steady_rmse_rpm": math.sqrt(statistics.mean(x*x for x in final)) if final else None,
        "steady_peak_abs_rpm": max(map(abs, final)) if final else None,
        "steady_actual_mean_rpm": statistics.mean(steady_rpm) if steady_rpm else None,
        "steady_actual_stddev_rpm": statistics.stdev(steady_rpm) if len(steady_rpm) > 1 else None,
        "steady_in_band_sample_ratio": sum(abs(w["final_mrpm"]) <= band(w) for _, w in steady)/len(steady) if steady else None,
        "observed_settling_after_reference_ms": settlement,
    }


def analyze(text):
    frames, errors, configs = parse(text)
    groups, previous, key, elapsed = [], None, None, 0
    observed_faults, timing = Counter(), {"over_limit_max": 0, "same_ms_max": 0, "max_interval_ms": 0}
    for frame in frames:
        fs, fm, fe, ft, cfg = (frame[n] for n in ("FS", "FM", "FE", "FT", "metadata"))
        current_key = (cfg["signature"], cfg["period_ms"], fm["owner_now"], fm["owner_epoch"], fs["request_mask"],
                       fs["enabled_mask"], fs["fault"], fs["active_fault"], fs["rearm"],
                       tuple(frame["FW"][w]["target_mrpm"] for w in (1, 2, 3)))
        split = frame["discontinuity"] or current_key != key
        gap = 0
        same_session = previous is not None and (previous["metadata"]["session"], previous["metadata"]["build"]) == (cfg["session"], cfg["build"])
        if same_session:
            seq_delta = delta(fs["seq"], previous["FS"]["seq"])
            sample_delta = delta(fs["sample_id"], previous["FS"]["sample_id"])
            gap = delta(fs["sample_ms"], previous["FS"]["sample_ms"])
            if seq_delta == 0 or seq_delta >= 0x80000000 or sample_delta == 0 or sample_delta >= 0x80000000 or gap == 0 or gap >= 0x80000000:
                errors.append({"line": frame["line"], "message": "duplicate or reversed sequence/sample/time; new metadata session required after reset"})
                key = None
                continue
            if seq_delta != 1 or gap > cfg["period_ms"]*1.5:
                split = True
                errors.append({"line": frame["line"], "message": f"observation gap: {gap} ms, {seq_delta-1} skipped frame IDs"})
            if any(fe[k] != previous["FE"][k] for k in ("skipped_reports", "dropped_lines")):
                split = True
                errors.append({"line": frame["line"], "message": "board reports skipped/dropped lines"})
            if previous["metadata"]["revision"] == cfg["revision"] and previous["metadata"]["signature"] != cfg["signature"]:
                errors.append({"line": frame["line"], "message": "configuration changed without revision"})
        if split or not groups:
            elapsed = 0
            groups.append({"metadata": cfg, "records": [], "source": fm["owner_now"], "source_epoch": fm["owner_epoch"]})
        else:
            elapsed += gap
        groups[-1]["records"].append((elapsed, frame))
        observed_faults[str(fs["fault"])] += 1
        for out, src in (("over_limit_max", "over_limit"), ("same_ms_max", "same_ms"), ("max_interval_ms", "max_interval_ms")):
            timing[out] = max(timing[out], ft[src])
        previous, key = frame, current_key
    segments = []
    for group in groups:
        records, cfg = group["records"], group["metadata"]
        segments.append({"session": cfg["session"], "revision": cfg["revision"], "build": cfg["build"],
                         "controller_policy": cfg["control"]["policy"], "source": group["source"],
                         "source_epoch": group["source_epoch"], "configuration": cfg,
                         "start_sample_ms": records[0][1]["FS"]["sample_ms"], "span_ms": records[-1][0],
                         "samples": len(records), "max_observed_gap_ms": max((records[i][0]-records[i-1][0] for i in range(1, len(records))), default=None),
                         "targets_rpm": [records[0][1]["FW"][w]["target_mrpm"]/1000 for w in (1, 2, 3)],
                         "wheels": [metrics(records, w, cfg) for w in (1, 2, 3)]})
    return {"schema": 1, "hardware_validation": False, "automatic_acceptance": False,
            "complete_metadata_blocks": len(configs), "complete_frames": len(frames),
            "analyzed_frames": sum(s["samples"] for s in segments), "quality_issues": errors,
            "observed_fault_masks": dict(observed_faults), "control_timing_cumulative_maxima": timing,
            "segments": segments, "limits": [
                "USB frames are decimated observations; peaks between samples are unknown.",
                "Saturation is a sample ratio, not exact duration. raw current is not amperes.",
                "No interpolation across gaps, resets, revisions, sources, targets or fault transitions.",
                "Settling uses sampled reference-arrived time and at least 200 ms observed dwell; no actuator response-time claim.",
                "No projectile speed, mechanical acceptance, tuning or automatic motor commands inferred from wheel RPM.",
                "No hardware provenance can be authenticated from a text log alone.",
            ]}


def markdown(report):
    lines = ["# 摩擦轮离线日志分析", "",
             f"完整帧 {report['complete_frames']}，参与分段 {report['analyzed_frames']}，质量问题 {len(report['quality_issues'])}。",
             "这是已保存文本的分析；不证明实物性能合格，也不输出运行或调参命令。", "",
             "| 段 | 会话 / 修订 | 来源 | 时长 ms | 轮 | 合格样本 | 跟踪 RMSE RPM | 峰值误差 RPM | 触限样本比例 | 稳态误差均值 RPM | 参考到位后观察稳定时间 ms |",
             "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    def display(value):
        if value is None:
            return "证据不足"
        return f"{value:.6g}" if isinstance(value, float) else str(value)
    for number, segment in enumerate(report["segments"], 1):
        for wheel in segment["wheels"]:
            cells = [number, f"{segment['session']} / {segment['revision']}", segment["source"],
                     segment["span_ms"], wheel["wheel"], wheel["usable_samples"],
                     wheel["tracking_rmse_rpm"], wheel["tracking_peak_abs_rpm"],
                     wheel["saturated_sample_ratio"], wheel["steady_mean_error_rpm"],
                     wheel["observed_settling_after_reference_ms"]]
            lines.append("| "+" | ".join(display(value) for value in cells)+" |")
    lines += ["", "质量问题：", ""]
    lines += [f"- 第 {issue['line']} 行：{issue['message']}" for issue in report["quality_issues"]] or ["未检测到格式或时序异常；这不意味着采样间隔内没有峰值。"]
    lines += ["", "20 ms 等降采样日志不能证明毫秒级掉速峰值；触限比例按样本计算，电流仍为 raw 单位。",
              "稳定时间从本段首次参考到位样本算起，需连续合格观测至少 200 ms（或更长的配置驻留时间）。",
              "分段、缺样、无效或故障样本不做插值；没有有效样本的指标为 null。", "",
              f"源文件 SHA256：{report.get('source_sha256', '未提供文件摘要')}", ""]
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--markdown", type=Path, help="Optional readable report; existing files are never overwritten")
    args = parser.parse_args()
    outputs = [args.output] + ([args.markdown] if args.markdown else [])
    if len({p.resolve() for p in [args.input]+outputs}) != 1+len(outputs) or any(p.exists() for p in outputs):
        parser.error("outputs must be distinct new files and must not overwrite raw evidence")
    report = analyze(args.input.read_text(encoding="utf-8-sig"))
    report["source_sha256"] = hashlib.sha256(args.input.read_bytes()).hexdigest()
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
    if args.markdown:
        with args.markdown.open("x", encoding="utf-8") as stream:
            stream.write(markdown(report))
    print(f'{report["analyzed_frames"]} frames, {len(report["segments"])} segments, {len(report["quality_issues"])} quality issues')
    return 0 if report["analyzed_frames"] and not report["quality_issues"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
