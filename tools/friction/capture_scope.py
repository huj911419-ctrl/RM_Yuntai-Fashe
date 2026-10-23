#!/usr/bin/env python3
"""Export frozen friction snapshots. --freeze explicitly freezes diagnostics ONLY."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import re
import sys
import time
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from usb_capture import Reader, CaptureError
from friction.scope import parse, analyze, csv_text


def collect(device, emit, freeze=False, clock=time.monotonic):
    reader = Reader(device, emit, clock)
    reader.synchronize()
    reader.send("stream off")
    reader.until(lambda line: "[OK] stream=0" in line, allow_banner=True)
    reader.quiet(allow_banner=True)
    reader.send("version")
    banner = reader.until(lambda line: line.startswith("[firmware]"), allow_banner=True)
    if not re.search(r"\bprofile=friction_bench(?: |$)", banner):
        raise CaptureError("firmware mismatch; no scope command sent")
    reader.quiet()

    def query(command, start):
        begin = len(reader.lines)
        reader.send(command)
        reader.until(lambda line: line == f"[scope_end] start={start} complete=1")
        lines = reader.lines[begin:]
        try:
            _, infos, _ = parse("\n".join(lines))
        except ValueError as error:
            raise CaptureError(str(error)) from error
        if len(infos) != 1:
            raise CaptureError("invalid scope metadata count")
        return infos[0], begin

    info, begin = query("scope freeze" if freeze else "scope", 0)
    if freeze:
        deadline = clock()+1.
        while info["pending"] and not info["frozen"] and clock() < deadline:
            info, begin = query("scope", 0)
    if not info["frozen"] or info["pending"]:
        raise CaptureError("ring is live or control task did not freeze it; no data export performed")
    first_data = begin
    for seq in range(info["first"], info["next"], 2):
        current, _ = query(f"scope {seq}", seq)
        if current != info:
            raise CaptureError("scope changed/reset during export")
    scope_text = "\n".join(reader.lines[first_data:])+"\n"
    try:
        result = analyze(scope_text)
    except ValueError as error:
        raise CaptureError(str(error)) from error
    return result | {"complete": True, "firmware_banner": banner, "scope_text": scope_text,
                     "freeze_requested": freeze, "motor_commands_sent": False}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", required=True, help="explicit port only; never auto-select/reconnect")
    p.add_argument("--freeze", action="store_true", help="one-way diagnostic freeze; leaves motor operation unchanged")
    p.add_argument("--output", required=True, type=Path, help="new folder only")
    a = p.parse_args()
    try:
        import serial
        a.output.mkdir(parents=True, exist_ok=False)
    except (ImportError, OSError) as error:
        p.exit(2, str(error)+"\n")
    result = {"complete": False, "port": a.port, "time": datetime.now().astimezone().isoformat(),
              "motor_commands_sent": False, "freeze_requested": a.freeze}
    status = 1
    try:
        with (a.output/"capture.txt").open("x", encoding="utf-8") as trace:
            def emit(line):
                trace.write(line+"\n")
                trace.flush()
            with serial.Serial(a.port, baudrate=115200, timeout=.02, write_timeout=.2) as device:
                result.update(collect(device, emit, a.freeze))
        scope_text = result.pop("scope_text")
        (a.output/"scope.txt").write_text(scope_text, encoding="utf-8")
        (a.output/"samples.csv").write_text(csv_text(scope_text), encoding="utf-8")
        status = 0
    except (OSError, ValueError, CaptureError) as error:
        result["complete"] = False
        result["error"] = str(error)
    except KeyboardInterrupt:
        result["complete"] = False
        result["error"] = "operator interrupted"; status = 130
    (a.output/"report.json").write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return status


if __name__ == "__main__":
    raise SystemExit(main())
