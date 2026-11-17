#!/usr/bin/env python3
"""Bounded offline gain search using production kernels and declared ASSUMED plants.

No serial imports, actuator commands, firmware edits or live parameter application.
The held-out scenario is evaluated once for the training winner, not searched.
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import itertools
import json
import math
from pathlib import Path
import struct
import subprocess

ROOT = Path(__file__).resolve().parents[2]
SCHEMA = "wavelab-offline-autotune/1"
FIELDS = {
    "friction": {"kp": (.001, 3.), "ki": (0., 3.)},
    "gimbal": {"angle_kp_s": (.001, 12.), "rate_kp_nm_s": (.001, 1.), "rate_ki_nm": (0., 2.)},
}
METRICS = ("rmse", "peak_error", "overshoot", "tail_rmse", "saturation_ratio", "peak_output")


def default_plan(profile):
    """Values are simulation fixtures, NEVER a commissioned hardware profile."""
    if profile == "friction":
        baseline = {"kp": .6, "ki": .4}
        grid = {"kp": [.3, .6, 1.2], "ki": [.1, .4, 1.]}
        limits = dict(rmse=60., peak_error=150., overshoot=50., tail_rmse=20., saturation_ratio=.1)
    elif profile == "gimbal":
        baseline = dict(angle_kp_s=4., rate_kp_nm_s=.2, rate_ki_nm=.1)
        grid = dict(angle_kp_s=[2., 4., 6., 8.], rate_kp_nm_s=[.1, .2, .4], rate_ki_nm=[0., .1, .3])
        limits = dict(rmse=.15, peak_error=.5, overshoot=.08, tail_rmse=.025, saturation_ratio=.1)
    else:
        raise ValueError("unknown profile")
    return dict(schema=SCHEMA, profile=profile, synthetic=True, baseline=baseline, grid=grid,
                limits=limits, max_candidates=64, validation_score_ratio=1.05)


def _number(value):
    if not isinstance(value, (float, int)) or isinstance(value, bool):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def _float32(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


def validate_plan(plan, profile):
    required = {"schema", "profile", "synthetic", "baseline", "grid", "limits", "max_candidates", "validation_score_ratio"}
    if not isinstance(plan, dict) or set(plan) != required:
        raise ValueError("plan has missing/unknown keys")
    if profile not in FIELDS or plan["profile"] != profile or plan["schema"] != SCHEMA or plan["synthetic"] is not True:
        raise ValueError("only explicit synthetic plans for the selected profile are supported")
    if type(plan["max_candidates"]) is not int or not 1 <= plan["max_candidates"] <= 128:
        raise ValueError("max_candidates must be 1..128")
    for key in ("baseline", "grid"):
        if not isinstance(plan[key], dict) or set(plan[key]) != set(FIELDS[profile]):
            raise ValueError("only declared gain fields may be searched; hardware bounds are immutable")
    normalized = copy.deepcopy(plan)
    for name, (low, high) in FIELDS[profile].items():
        options = plan["grid"][name]
        if not isinstance(options, list) or not options or len(options) > 128:
            raise ValueError("each gain needs a nonempty bounded candidate list")
        values = [plan["baseline"][name], *options]
        if any(not _number(value) or not low <= value <= high for value in values):
            raise ValueError(f"{name} exceeds the runner's fixed simulation envelope")
        normalized["baseline"][name] = _float32(values[0])
        normalized["grid"][name] = [_float32(value) for value in options]
        if len(set(normalized["grid"][name])) != len(options):
            raise ValueError("duplicate float32 candidate values")
    if math.prod(len(values) for values in plan["grid"].values()) > plan["max_candidates"]:
        raise ValueError("candidate grid exceeds declared experiment budget")
    expected_limits = set(METRICS) - {"peak_output"}
    if not isinstance(plan["limits"], dict) or set(plan["limits"]) != expected_limits:
        raise ValueError("all rejection thresholds must be declared")
    if any(not _number(value) or value <= 0 for value in plan["limits"].values()):
        raise ValueError("thresholds must be positive finite numbers")
    if plan["limits"]["saturation_ratio"] > 1:
        raise ValueError("saturation ratio must not exceed 1")
    if not _number(plan["validation_score_ratio"]) or not 1. <= plan["validation_score_ratio"] <= 1.1:
        raise ValueError("validation_score_ratio must be 1..1.1")
    return normalized


def _strict_pairs(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON key: {key}")
        result[key] = value
    return result


def load_plan(path):
    if Path(path).stat().st_size > 65536:
        raise ValueError("plan is larger than 64 KiB")
    return json.loads(Path(path).read_text(encoding="utf-8"), object_pairs_hook=_strict_pairs,
                      parse_constant=lambda value: (_ for _ in ()).throw(ValueError(value)))


def run_case(binary, profile, gains, scenario, trace=None):
    values = [gains[field] for field in FIELDS[profile]]
    if profile == "friction":
        values.append(0.)  # D stays disabled; it is not part of this search.
    args = [str(Path(binary).resolve()), profile, *(format(value, ".9g") for value in values), scenario, "8"]
    if trace is not None:
        args.append(str(Path(trace).resolve()))
    response = subprocess.run(args, check=True, capture_output=True, text=True, timeout=20)
    result = json.loads(response.stdout, object_pairs_hook=_strict_pairs,
                        parse_constant=lambda value: (_ for _ in ()).throw(ValueError(value)))
    expected_samples = 3750 if profile == "gimbal" else 7500
    if (result.get("synthetic") is not True or result.get("hardware_io") is not False or
            result.get("profile") != profile or result.get("scenario") != scenario or
            type(result.get("samples")) is not int or result["samples"] != expected_samples or
            result.get("duration_s") != 8):
        raise ValueError("runner did not produce the expected bounded synthetic experiment")
    if any(not _number(result.get(key)) or result[key] < 0 for key in METRICS):
        raise ValueError("missing, nonfinite or negative measurement; cannot rank candidate")
    if result["saturation_ratio"] > 1 or result["peak_output"] > (1.000001 if profile == "gimbal" else 1500.001):
        raise ValueError("runner violated immutable model output bounds")
    return result


def assess(metrics, limits):
    """All thresholds are hard rejections; score is used only for eligible cases."""
    reasons = [key for key, bound in limits.items() if metrics[key] > bound]
    score = sum(metrics[key] / limits[key] for key in ("rmse", "overshoot", "tail_rmse", "saturation_ratio"))
    if not math.isfinite(score):
        raise ValueError("nonfinite score")
    return {"eligible": not reasons, "rejected_by": reasons, "score": score}


def select_result(baseline, winner, validation_ratio):
    """Return selection without searching the held-out scenario."""
    candidate_ok = winner["validation"]["assessment"]["eligible"]
    base_ok = baseline["train"]["assessment"]["eligible"] and baseline["validation"]["assessment"]["eligible"]
    if candidate_ok and winner["train"]["assessment"]["eligible"]:
        if not base_ok or winner["validation"]["assessment"]["score"] <= baseline["validation"]["assessment"]["score"] * validation_ratio:
            return winner, "training_winner_passed_held_out_checks"
    return (baseline, "candidate_rejected_retained_baseline") if base_ok else (None, "no_eligible_baseline_or_winner")


def _manifest(profile, gains, title):
    unit = "rad" if profile == "gimbal" else "rpm"
    output_unit = "N*m" if profile == "gimbal" else "C620_raw"
    names = dict(ref="ref", feedback="feedback", output="output", p_term="p_term", i_term="i_term", d_term="d_term")
    if profile == "gimbal":
        names = dict(outer_ref="ref", outer_feedback="feedback", inner_ref="inner_ref", inner_feedback="inner_feedback", output="output")
    signals = {key: {"column": column, "unit": output_unit if key in ("output", "p_term", "i_term", "d_term") else
                     "rad/s" if key.startswith("inner_") else unit} for key, column in names.items()}
    controller = dict(form="production PIDCalculate, error=(reference_rpm-feedback_rpm)*6 deg/s; conditional integration; kd=0",
                      kp=gains.get("kp"), ki=gains.get("ki"), kd=0., output_min=-1500., output_max=1500.)
    loops = [dict(name="wheel speed", reference="ref", feedback="feedback", output="output", period_s=.001, controller=controller)]
    if profile == "gimbal":
        loops = [dict(name="joint angle", reference="outer_ref", feedback="outer_feedback", output="inner_ref", period_s=.002,
                      controller=dict(form="production GimbalServo angle P, rate limited", kp=gains["angle_kp_s"], output_min=-1., output_max=1.)),
                 dict(name="joint rate", reference="inner_ref", feedback="inner_feedback", output="output", period_s=.002,
                      controller=dict(form="production GimbalServo PI, conditional integration", kp=gains["rate_kp_nm_s"],
                                      ki=gains["rate_ki_nm"], output_min=-1., output_max=1.))]
    return dict(schema_version="1.0", name=title, profile="cascade_pid" if profile == "gimbal" else "pid",
                data=dict(file="samples.csv", time_column="time_s", time_unit="s"), signals=signals, loops=loops,
                limits={"output": dict(min=-1. if profile == "gimbal" else -1500., max=1. if profile == "gimbal" else 1500.)},
                metadata=dict(synthetic=True, conditions="Fixed assumed plant, held-out inertia/delay/noise; no device IO",
                              controller_period_s=.002 if profile == "gimbal" else .001,
                              gains=gains, firmware_runtime=False, note="Not M3508/DM4310 measured performance or commissioned gains"))


def _write_json(path, data):
    with Path(path).open("x", encoding="utf-8") as stream:
        json.dump(data, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


def run_autotune(profile, output, binary, plan=None):
    """Create a new evidence directory and return report; failures preserve evidence.

    Output gain values are synthetic candidates. This function NEVER applies them.
    """
    plan = validate_plan(default_plan(profile) if plan is None else plan, profile)
    output, binary = Path(output), Path(binary)
    if not binary.is_file():
        raise ValueError("build the host tuning_runner executable first")
    output.mkdir(parents=True, exist_ok=False)
    report = dict(schema=SCHEMA, profile=profile, complete=False, synthetic=True, hardware_io=False,
                  hardware_approved=False, applied_to_device=False, selection=None,
                  model=dict(measured=False, duration_s=8, training="nominal plant",
                             validation="inertia x1.8, delayed/noisy feedback and load pulse",
                             plant="J=0.02 kg*m^2, damping=0.08 N*m*s/rad, Coulomb=0.008 N*m" if profile == "gimbal" else
                             "J=0.0002 kg*m^2, damping=0.00008 N*m*s/rad, Coulomb=0.004 N*m, torque=raw*0.0001 N*m",
                             output_limit=1. if profile == "gimbal" else 1500.,
                             scope="production control kernels only; no bus, firmware state machine, backlash, thermal or projectile model"),
                  plan=plan, executable_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(), cases=[])
    _write_json(output / "plan.json", plan)
    try:
        def experiment(gains, scenario):
            metrics = run_case(binary, profile, gains, scenario)
            return dict(metrics=metrics, assessment=assess(metrics, plan["limits"]))

        baseline = dict(gains=plan["baseline"], train=experiment(plan["baseline"], "train"))
        report["baseline"] = baseline
        candidates = []
        for point in itertools.product(*(plan["grid"][key] for key in FIELDS[profile])):
            gains = dict(zip(FIELDS[profile], point))
            candidate = baseline if gains == baseline["gains"] else dict(gains=gains, train=experiment(gains, "train"))
            candidates.append(candidate)
        report["cases"] = candidates
        eligible = [case for case in [baseline, *candidates] if case["train"]["assessment"]["eligible"]]
        winner = min(eligible, key=lambda case: case["train"]["assessment"]["score"]) if eligible else baseline
        baseline["validation"] = experiment(baseline["gains"], "validation")
        if winner is not baseline:
            winner["validation"] = experiment(winner["gains"], "validation")
        selected, reason = select_result(baseline, winner, plan["validation_score_ratio"])
        report.update(training_winner=winner["gains"], selection=selected["gains"] if selected else None,
                      selection_reason=reason, accepted=selected is not None)
        manifests = []
        for name, case in (("baseline", baseline), ("selected", selected)):
            if case is None:
                continue
            for scenario in ("train", "validation"):
                directory = output / f"{name}-{scenario}"
                directory.mkdir()
                replay = run_case(binary, profile, case["gains"], scenario, directory / "samples.csv")
                if replay != case[scenario]["metrics"]:
                    raise ValueError("deterministic replay differs; candidate evidence invalid")
                manifest = _manifest(profile, case["gains"], f"SYNTHETIC {profile} {name} {scenario}")
                manifest["metadata"]["scenario"] = scenario
                _write_json(directory / "manifest.json", manifest)
                manifests.append(str(directory / "manifest.json"))
        report.update(complete=True, wave_sessions=manifests)
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    _write_json(output / "report.json", report)
    if not report["complete"]:
        raise ValueError(f"offline experiment failed; evidence kept in {output}: {report['error']}")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", required=True, choices=tuple(FIELDS))
    parser.add_argument("--output", required=True, type=Path, help="new evidence directory")
    parser.add_argument("--binary", type=Path, default=ROOT / "build/host-tests/tuning_runner")
    parser.add_argument("--plan", type=Path, help="explicit bounded synthetic candidate grid")
    args = parser.parse_args()
    try:
        result = run_autotune(args.profile, args.output, args.binary, load_plan(args.plan) if args.plan else None)
    except (OSError, ValueError) as error:
        parser.exit(2, str(error) + "\n")
    print(json.dumps({"complete": result["complete"], "synthetic": True, "applied_to_device": False,
                      "accepted": result["accepted"], "selection": result["selection"],
                      "report": str(args.output / "report.json")}, ensure_ascii=False))
    return 0 if result["accepted"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
