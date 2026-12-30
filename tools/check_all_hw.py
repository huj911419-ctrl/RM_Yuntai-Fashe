#!/usr/bin/env python3
"""One-click full-hardware checker for DM-MC02 (friction_bench).

Supports three transports (auto-selected in order):
  1. usb: /dev/ttyACM* CDC text console
  2. bt:  Bluetooth RFCOMM console (default 20:26:41:ED:CC:57, ch 1)
  3. swd: Non-intrusive live RAM + FDCAN register read via OpenOCD CMSIS-DAP

Uses Python standard library only. Never modifies board state except optional
--reset-counters on USB/BT (`hw reset`).
"""
from __future__ import annotations

import argparse
import glob
import math
import os
import re
import select
import socket
import struct
import subprocess
import sys
import termios
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

DEFAULT_BT_MAC = "20:26:41:ED:CC:57"
DEFAULT_OPENOCD = "/home/hjj/Development/Embedded/flash-tools/bin/openocd"
REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_ELF = REPO_ROOT / "build" / "friction_bench" / "Meta-Embedded-NG-friction_bench.elf"

FDCAN1_ECR_ADDR = 0x4000A040
FDCAN2_ECR_ADDR = 0x4000A440

S1_NAMES = {1: "上(停)", 3: "中(低/原高)", 2: "下(高速)"}
S2_NAMES = {1: "上", 3: "中", 2: "下"}
FEEDER_STATE_NAMES = {0: "停用", 1: "就绪", 2: "推进", 3: "反转", 4: "到位", 5: "故障"}
DM_STAGE_NAMES = {
    0: "UNCFG", 1: "STOP", 2: "CHK", 3: "READY", 4: "PRIMED",
    5: "START", 6: "RUN", 7: "FAULT",
}
HT_STAGE_NAMES = {
    0: "UNCONFIGURED", 1: "WAIT", 2: "STOPPING", 3: "READY",
    4: "PRIMING", 5: "RUN", 6: "FAULT",
}
ATTITUDE_STATE_NAMES = {0: "INIT", 1: "TRACK", 2: "CALIB", 3: "FAULT"}
SENSOR_STATE_NAMES = {0: "INIT", 1: "OFF", 2: "ID", 3: "CFG", 4: "CAL", 5: "READY", 6: "FAULT"}


def parse_kv(line: str) -> Dict[str, str]:
    result: Dict[str, str] = {}
    for token in line.split(","):
        if "=" in token:
            k, v = token.split("=", 1)
            result[k.strip()] = v.strip()
    return result


def parse_int(val: Optional[str], default: int = 0) -> int:
    if val is None:
        return default
    try:
        return int(val, 0)
    except ValueError:
        return default


def decode_fdcan_regs(ecr: int, psr: int) -> Dict[str, int]:
    return {
        "tec": ecr & 0xFF,
        "rec": (ecr >> 8) & 0x7F,
        "rp": (ecr >> 15) & 0x1,
        "cel": (ecr >> 16) & 0xFF,
        "lec": psr & 0x7,
        "act": (psr >> 3) & 0x3,
        "ep": (psr >> 5) & 0x1,
        "ew": (psr >> 6) & 0x1,
        "bo": (psr >> 7) & 0x1,
        "dlec": (psr >> 8) & 0x7,
    }


def format_bus_status(name: str, regs: Dict[str, int], rej: Optional[int] = None, ovf: Optional[int] = None) -> Tuple[str, bool]:
    if regs["bo"]:
        st = "BUS_OFF"
        bad = True
    elif regs["ep"]:
        st = "PASSIVE"
        bad = True
    elif regs["ew"]:
        st = "WARNING"
        bad = True
    else:
        st = "正常"
        bad = False
    extra = f"TEC={regs['tec']} REC={regs['rec']} LEC={regs['lec']}"
    if rej is not None and ovf is not None:
        extra += f" 拒={rej} 溢={ovf}"
    return f"{name}:{st}({extra})", bad


def print_header(mode_label: str, duration: float) -> None:
    print(f"======== DM-MC02 一键硬件体检 ({mode_label}, 采样 {duration:.1f}s) ========")


def print_footer(issues: List[str]) -> int:
    print("-" * 64)
    if not issues:
        print("结论: [PASS] 所有已检测硬件与总线正常")
        return 0
    print(f"结论: [异常] 发现 {len(issues)} 项问题: " + "、".join(issues))
    return 1


# ---------------------------------------------------------------------------
# Serial / Bluetooth Console Transport
# ---------------------------------------------------------------------------

class UsbSerialLink:
    def __init__(self, port: str) -> None:
        self.port = port
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def send_and_read(self, cmd: str, wait_s: float = 0.30, idle_s: float = 0.25) -> str:
        os.write(self.fd, cmd.encode("utf-8"))
        time.sleep(wait_s)
        chunks: List[bytes] = []
        deadline = time.monotonic() + idle_s
        while True:
            rem = deadline - time.monotonic()
            if rem <= 0:
                break
            r, _, _ = select.select([self.fd], [], [], rem)
            if not r:
                break
            try:
                data = os.read(self.fd, 4096)
            except BlockingIOError:
                continue
            if not data:
                break
            chunks.append(data)
            deadline = time.monotonic() + idle_s
        return b"".join(chunks).decode("utf-8", errors="replace")

    def close(self) -> None:
        os.close(self.fd)


class BtLink:
    def __init__(self, mac: str) -> None:
        self.mac = mac
        self.sock = self._connect_once(mac)

    @staticmethod
    def _connect_once(mac: str) -> socket.socket:
        def attempt() -> socket.socket:
            s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
            s.settimeout(3.5)
            s.connect((mac, 1))
            return s

        try:
            return attempt()
        except OSError as exc:
            if exc.errno == 16:  # Device or resource busy
                subprocess.run(
                    ["bluetoothctl", "disconnect", mac],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                time.sleep(1.0)
                return attempt()
            raise

    def send_and_read(self, cmd: str, wait_s: float = 0.32, idle_s: float = 0.30) -> str:
        self.sock.sendall(cmd.encode("utf-8"))
        time.sleep(wait_s)
        chunks: List[bytes] = []
        self.sock.settimeout(idle_s)
        while True:
            try:
                data = self.sock.recv(4096)
            except socket.timeout:
                break
            if not data:
                break
            chunks.append(data)
        return b"".join(chunks).decode("utf-8", errors="replace")

    def close(self) -> None:
        self.sock.close()


def parse_console_snapshot(hw_txt: str, gimbal_txt: str, feed_txt: str, raw_txt: str) -> Dict:
    snap: Dict = {"wheels": {}}

    # Remote
    m = re.search(r"\[remote\]\s+(\S+).*?frames=(\d+)\s+bytes=(\d+)\s+errors=(\d+)\s+overflow=(\d+)", raw_txt)
    if m:
        snap["remote"] = {
            "online": m.group(1) == "ONLINE",
            "frames": int(m.group(2)),
            "bytes": int(m.group(3)),
            "errors": int(m.group(4)),
            "overflow": int(m.group(5)),
        }
    m = re.search(r"\[remote_input\]\s+S1=(\d+)\s+S2=(\d+)", raw_txt)
    if m and "remote" in snap:
        snap["remote"]["s1"] = int(m.group(1))
        snap["remote"]["s2"] = int(m.group(2))

    # Friction gate & wheels
    m = re.search(r"\[friction_gate\]\s+requested=(\d+)\s+enabled=(\d+)\s+online=(\d+)\s+rearm=(\d+)\s+active_fault=(0x[0-9a-fA-F]+)\s+latched_fault=(0x[0-9a-fA-F]+)", raw_txt)
    if m:
        snap["friction_gate"] = {
            "req": int(m.group(1)),
            "en": int(m.group(2)),
            "online": int(m.group(3)),
            "rearm": int(m.group(4)),
            "active_fault": int(m.group(5), 16),
            "latched_fault": int(m.group(6), 16),
        }
    for idx in (1, 2, 3):
        wm = re.search(rf"\[F{idx}\]\s+(\S+).*?age_ms=(\d+)\s+temp_C=(-?\d+)\s+iq_raw=(-?\d+)", raw_txt)
        sm = re.search(rf"\[F{idx}_speed\]\s+target_rpm=(-?\d+)\s+ref_rpm=(-?\d+)\s+actual_rpm=(-?\d+)", raw_txt)
        if wm:
            snap["wheels"][idx] = {
                "online": wm.group(1) == "ONLINE",
                "state": wm.group(1),
                "age_ms": int(wm.group(2)),
                "temp_c": int(wm.group(3)),
                "iq_raw": int(wm.group(4)),
                "target_rpm": int(sm.group(1)) if sm else 0,
                "actual_rpm": int(sm.group(3)) if sm else 0,
            }

    # CAN1 / CAN2 from status raw
    for bus in (1, 2):
        cm = re.search(rf"\[CAN{bus}\]\s+(\S+).*?TEC=(\d+)\s+REC=(\d+)\s+LEC=(\d+)", raw_txt)
        if cm:
            snap[f"can{bus}"] = {
                "state": cm.group(1),
                "tec": int(cm.group(2)),
                "rec": int(cm.group(3)),
                "lec": int(cm.group(4)),
            }

    # Feeder
    for key in ("FEEDER_STATE", "FEEDER_DRIVE", "FEEDER_CMD"):
        fm = re.search(rf"{key},([^\r\n]+)", feed_txt)
        if fm:
            snap[key.lower()] = fm.group(1)

    # Gimbal
    for key in ("GIMBAL_MAIN", "PITCH_DRIVE", "PITCH_CTRL", "YAW_DRIVE", "GIMBAL_IMU", "YAW_HANDOVER", "GIMBAL_PORT"):
        gm = re.search(rf"{key},([^\r\n]+)", gimbal_txt)
        if gm:
            snap[key.lower()] = parse_kv(gm.group(1))

    # Extract concise hardware alert summary from hw report if present
    hm = re.search(r"【([^】]+)】([^\r\n]*)", hw_txt)
    if hm:
        snap["hw_banner"] = f"【{hm.group(1)}】{hm.group(2).strip()}"

    return snap


def capture_console(link, reset_counters: bool, duration: float, show_raw: bool) -> int:
    if reset_counters:
        r = link.send_and_read("hw reset\n", 0.30, 0.25)
        if show_raw:
            print("=== hw reset ===\n" + r.strip())

    def grab() -> Tuple[Dict, Dict[str, str]]:
        hw_txt = link.send_and_read("hw\n", 0.32, 0.25)
        gimbal_txt = link.send_and_read("gimbal status\n", 0.28, 0.22)
        feed_txt = link.send_and_read("feed status\n", 0.28, 0.22)
        raw_txt = link.send_and_read("status raw\n", 0.40, 0.30)
        return parse_console_snapshot(hw_txt, gimbal_txt, feed_txt, raw_txt), {
            "hw": hw_txt, "gimbal": gimbal_txt, "feed": feed_txt, "raw": raw_txt,
        }

    t0 = time.monotonic()
    s0, r0 = grab()
    rem = duration - (time.monotonic() - t0)
    if rem > 0:
        time.sleep(rem)
    dt = max(time.monotonic() - t0, 1e-6)
    s1, r1 = grab()

    if show_raw:
        for k, v in r1.items():
            print(f"=== RAW {k} ===\n{v.strip()}")

    issues: List[str] = []

    # Remote
    rc0, rc1 = s0.get("remote"), s1.get("remote")
    if rc1:
        dframes = rc1["frames"] - (rc0["frames"] if rc0 else rc1["frames"])
        derr = rc1["errors"] - (rc0["errors"] if rc0 else rc1["errors"])
        dovf = rc1["overflow"] - (rc0["overflow"] if rc0 else rc1["overflow"])
        s1_lbl = S1_NAMES.get(rc1.get("s1", -1), str(rc1.get("s1")))
        s2_lbl = S2_NAMES.get(rc1.get("s2", -1), str(rc1.get("s2")))
        st = "正常" if rc1["online"] and derr == 0 and dovf == 0 else "异常"
        if not rc1["online"]:
            issues.append("遥控离线")
        elif derr > 0 or dovf > 0:
            issues.append("遥控串口新增错")
        print(f"[遥控]  {st:4s} S1={s1_lbl} S2={s2_lbl} | +{dframes}帧/{dt:.1f}s 串口错={rc1['errors']}(+{derr}) 溢出={rc1['overflow']}(+{dovf})")
    else:
        print("[遥控]  未知 (未解析到 [remote])")
        issues.append("遥控状态未读到")

    # Friction wheels
    fg = s1.get("friction_gate")
    for idx in (1, 2, 3):
        w = s1["wheels"].get(idx)
        if not w:
            print(f"[F{idx}]    未知")
            issues.append(f"F{idx}未读到")
            continue
        ok = w["online"]
        if not ok:
            issues.append(f"F{idx}掉线")
        st = "正常" if ok else f"掉线({w['state']})"
        print(f"[F{idx}]    {st:10s} CAN1/ID{idx} {w['actual_rpm']:5d} RPM (目标{w['target_rpm']}) {w['temp_c']}℃ iq={w['iq_raw']} age={w['age_ms']}ms")
    if fg and (fg["active_fault"] != 0 or fg["latched_fault"] != 0):
        print(f"[摩擦锁] active_fault=0x{fg['active_fault']:x} latched_fault=0x{fg['latched_fault']:x} rearm={fg['rearm']}")
        issues.append(f"摩擦轮故障0x{fg['latched_fault']:x}")

    # Feeder
    fs_raw = s1.get("feeder_state", "")
    fd_raw = s1.get("feeder_drive", "")
    fc_raw = s1.get("feeder_cmd", "")
    fc0_raw = s0.get("feeder_cmd", "")
    if fd_raw:
        fd_kv = parse_kv(fd_raw)
        fs_state = fs_raw.split(",")[0] if fs_raw else "?"
        fs_kv = parse_kv(fs_raw)
        c1_m = re.search(r"canned=(\d+)/(\d+)/(\d+)/(\d+)", fc_raw)
        c0_m = re.search(r"canned=(\d+)/(\d+)/(\d+)/(\d+)", fc0_raw)
        drx = int(c1_m.group(1)) - int(c0_m.group(1)) if (c1_m and c0_m) else 0
        avail = parse_int(fd_kv.get("available"))
        ffault = parse_int(fs_kv.get("fault"))
        dfault = parse_int(fd_kv.get("fault"))
        temp_c = parse_int(fd_kv.get("temp_c")) / 1000.0
        deg = parse_int(fd_kv.get("angle_mrad")) / 1000.0 * (180.0 / math.pi)
        ok = (avail == 1 and dfault == 0 and drx > 0)
        if not ok:
            issues.append("拨盘异常")
        fb_lbl = ("正常" if ffault == 0 else "正常(待解锁)") if ok else "异常"
        print(f"[拨盘]  {fb_lbl:10s} CAN1/ID0 {fs_state} {deg:.1f}° {temp_c:.0f}℃ | +{drx}帧/{dt:.1f}s fault=0x{ffault:x}/0x{dfault:x}")
    else:
        print("[拨盘]  未知")
        issues.append("拨盘未读到")

    # Pitch & Yaw
    pd = s1.get("pitch_drive", {})
    pt0 = s0.get("gimbal_port", {})
    pt1 = s1.get("gimbal_port", {})
    if pd:
        on = parse_int(pd.get("on"))
        fault = parse_int(pd.get("fault"))
        stage = pd.get("stage", "?")
        deg = parse_int(pd.get("mech_mrad")) / 1000.0 * (180.0 / math.pi)
        d_dm_rx = parse_int(pt1.get("dm_rx")) - parse_int(pt0.get("dm_rx"))
        d_dm_tx = parse_int(pt1.get("dm_tx")) - parse_int(pt0.get("dm_tx"))
        ok = (fault == 0 and stage in ("READY", "PRIMED", "START", "RUN") and d_dm_rx > 0)
        if not ok:
            issues.append("Pitch异常")
        p_lbl = ("正常(闭环)" if on == 1 else "正常(待机)") if ok else "异常"
        print(f"[Pitch] {p_lbl:8s} CAN2/0x04 {stage} {deg:.1f}° temp={pd.get('temp_C')}℃ | dm_rx+{d_dm_rx} dm_tx+{d_dm_tx} fault=0x{fault:x}")
    else:
        print("[Pitch] 未知")
        issues.append("Pitch未读到")

    yd = s1.get("yaw_drive", {})
    yh = s1.get("yaw_handover", {})
    yd0 = s0.get("yaw_drive", {})
    ext = parse_int(yh.get("ext")) if yh else 0
    if yd:
        model_ok = parse_int(yd.get("model_ok"))
        seen = parse_int(yd.get("seen"))
        mode = parse_int(yd.get("mode"))
        fault = parse_int(yd.get("fault"))
        fc = parse_int(yd.get("fc"))
        d_ht_tx = parse_int(pt1.get("ht_tx")) - parse_int(pt0.get("ht_tx"))
        d_ht_rx = parse_int(pt1.get("ht_rx")) - parse_int(pt0.get("ht_rx"))
        d_ovf = parse_int(pt1.get("ht_ovf")) - parse_int(pt0.get("ht_ovf"))
        d_rej = parse_int(pt1.get("ht_rej")) - parse_int(pt0.get("ht_rej"))
        pos_raw = parse_int(yd.get("pos_raw"))
        pos_delta = pos_raw - parse_int(yd0.get("pos_raw"))
        deg = parse_int(yd.get("mech_mrad")) / 1000.0 * (180.0 / math.pi)
        if ext:
            ok = (seen == 1 and fc == 0 and d_ht_rx > 0 and d_ovf == 0 and d_rej == 0)
            mon_lbl = "仅监测不控制(被动监听)" if (d_ht_tx == 0 and d_ht_rx > 0) else "仅监测不控制(10Hz查询)"
            if not ok:
                issues.append("Yaw(HT5036)异常")
            print(f"[Yaw]   {'正常' if ok else '异常':4s} CAN2/HT1 {mon_lbl} {deg:.2f}° pos={pos_raw}(Δ{pos_delta:+d}) mode=0x{mode:x} | tx+{d_ht_tx} rx+{d_ht_rx} rej+{d_rej} ovf+{d_ovf} fc=0x{fc:x}")
        else:
            ok = (model_ok == 1 and seen == 1 and fault == 0 and fc == 0 and d_ht_rx > 0 and d_ovf == 0 and d_rej == 0)
            if not ok:
                issues.append("Yaw(HT5036)异常")
            print(f"[Yaw]   {'正常' if ok else '异常':4s} CAN2/HT1 {yd.get('stage')} model={model_ok} {deg:.2f}° pos={pos_raw}(Δ{pos_delta:+d}) mode=0x{mode:x} | tx+{d_ht_tx} rx+{d_ht_rx} rej+{d_rej} ovf+{d_ovf} fault=0x{fault:x} fc=0x{fc:x}")
    else:
        print("[Yaw]   未知")

    # IMU
    imu = s1.get("gimbal_imu", {})
    if imu:
        ast = parse_int(imu.get("ast"))
        af = parse_int(imu.get("afault"))
        sf = parse_int(imu.get("sfault"))
        r = parse_int(imu.get("roll_mrad")) / 1000.0 * (180.0 / math.pi)
        p = parse_int(imu.get("pitch_mrad")) / 1000.0 * (180.0 / math.pi)
        y = parse_int(imu.get("yaw_mrad")) / 1000.0 * (180.0 / math.pi)
        ok = (ast == 1 and af == 0 and sf == 0)
        if not ok:
            issues.append("IMU异常")
        print(f"[IMU]   {'正常' if ok else '异常':4s} BMI088 R={r:.1f}° P={p:.1f}° Y={y:.1f}° cal={imu.get('cal')} fault=0x{sf:x}/0x{af:x}")

    # CAN1 / CAN2
    bus_parts = []
    for bus in (1, 2):
        c = s1.get(f"can{bus}")
        if c:
            is_bad = c["state"] == "BUS_OFF" or c["tec"] >= 128 or c["rec"] >= 128
            if is_bad:
                issues.append(f"CAN{bus}总线故障")
            st_lbl = "BUS_OFF" if c["state"] == "BUS_OFF" else ("被动错" if is_bad else "正常")
            bus_parts.append(f"CAN{bus}:{st_lbl}(TEC={c['tec']} REC={c['rec']} LEC={c['lec']})")
    if bus_parts:
        print("[总线]  " + "  ".join(bus_parts))

    if "hw_banner" in s1:
        print(f"[板载]  {s1['hw_banner']}")

    return print_footer(issues)


# ---------------------------------------------------------------------------
# SWD Non-Intrusive Live Memory Transport (OpenOCD + GDB symbol resolution)
# ---------------------------------------------------------------------------

def resolve_elf_layout(elf: Path) -> Dict[str, int]:
    exprs = {
        "step_ft": "&'hardware_health.c'::step_ft",
        "step_rc": "&'hardware_health.c'::step_rc",
        "step_fb": "&'hardware_health.c'::step_fb",
        "step_gb": "&'hardware_health.c'::step_gb",
        "trk_remote": "&'hardware_health.c'::trk_remote",
        "trk_wheel": "&'hardware_health.c'::trk_wheel",
        "trk_feeder": "&'hardware_health.c'::trk_feeder",
        "trk_pitch": "&'hardware_health.c'::trk_pitch",
        "trk_yaw": "&'hardware_health.c'::trk_yaw",
        "trk_imu": "&'hardware_health.c'::trk_imu",
        "ht_ovf": "&'gimbal_bench_port.c'::ht_ovf_count",
        "ht_rej": "&'gimbal_bench_port.c'::ht_rej_count",
        "ht_tx": "&'gimbal_bench_port.c'::ht_tx_count",
        "ht_rx": "&'gimbal_bench_port.c'::ht_rx_count",
        "dm_rej": "&'gimbal_bench_port.c'::dm_rej_count",
        "dm_tx": "&'gimbal_bench_port.c'::dm_tx_count",
        "dm_rx": "&'gimbal_bench_port.c'::dm_rx_count",
        # Friction_Telemetry_s
        "ft_fb0": "&((Friction_Telemetry_s *)0)->status.feedback[0]",
        "ft_fb_sz": "sizeof(Friction_Feedback_s)",
        "ft_fault": "&((Friction_Telemetry_s *)0)->status.fault",
        "ft_active_fault": "&((Friction_Telemetry_s *)0)->status.active_fault",
        "ft_online_mask": "&((Friction_Telemetry_s *)0)->status.online_mask",
        "ft_enabled_mask": "&((Friction_Telemetry_s *)0)->status.enabled_mask",
        "ft_rearm": "&((Friction_Telemetry_s *)0)->status.rearm_required",
        "ft_req_rpm0": "&((Friction_Telemetry_s *)0)->status.requested_rpm[0]",
        # FrictionRemoteBenchStatus_s
        "rc_online": "&((FrictionRemoteBenchStatus_s *)0)->remote.online",
        "rc_s1": "&((FrictionRemoteBenchStatus_s *)0)->remote.input.s1",
        "rc_s2": "&((FrictionRemoteBenchStatus_s *)0)->remote.input.s2",
        "rc_uart_err": "&((FrictionRemoteBenchStatus_s *)0)->port.uart_errors",
        "rc_uart_ovf": "&((FrictionRemoteBenchStatus_s *)0)->port.overflows",
        "rc_frames": "&((FrictionRemoteBenchStatus_s *)0)->accepted_frames",
        # FeederBenchStatus_s
        "fb_state": "&((FeederBenchStatus_s *)0)->feeder.state",
        "fb_fault": "&((FeederBenchStatus_s *)0)->feeder.fault",
        "fb_drive_state": "&((FeederBenchStatus_s *)0)->drive_state",
        "fb_drive_fault": "&((FeederBenchStatus_s *)0)->drive_fault",
        "fb_avail": "&((FeederBenchStatus_s *)0)->drive_available",
        "fb_have_fb": "&((FeederBenchStatus_s *)0)->drive_have_feedback",
        "fb_angle": "&((FeederBenchStatus_s *)0)->disk_angle_rad",
        "fb_temp": "&((FeederBenchStatus_s *)0)->temperature_c",
        "fb_rx": "&((FeederBenchStatus_s *)0)->port_received",
        "fb_tx": "&((FeederBenchStatus_s *)0)->port_sent",
        # GimbalBenchStatus_s
        "gb_rt": "&((GimbalBenchStatus_s *)0)->runtime",
        "gb_imu": "&((GimbalBenchStatus_s *)0)->imu",
        # DualRuntimeStatus_s
        "rt_drive_state": "&((DualRuntimeStatus_s *)0)->drive_state[0]",
        "rt_drive_fault": "&((DualRuntimeStatus_s *)0)->drive_fault[0]",
        "rt_motor": "&((DualRuntimeStatus_s *)0)->motor[0]",
        "rt_motor_sz": "sizeof(DmMitFeedback_s)",
        "dm_mos_temp": "&((DmMitFeedback_s *)0)->mos_temperature_c",
        "dm_rotor_temp": "&((DmMitFeedback_s *)0)->rotor_temperature_c",
        "dm_on": "&((DmMitFeedback_s *)0)->on",
        "rt_mech": "&((DualRuntimeStatus_s *)0)->mechanical_rad[0]",
        "rt_fbcnt": "&((DualRuntimeStatus_s *)0)->feedback_count[0]",
        "rt_ht_state": "&((DualRuntimeStatus_s *)0)->yaw_ht_state",
        "rt_ht_fault": "&((DualRuntimeStatus_s *)0)->yaw_ht_fault",
        "rt_ht_motor": "&((DualRuntimeStatus_s *)0)->yaw_ht_motor",
        "rt_ht_seen": "&((DualRuntimeStatus_s *)0)->yaw_ht_seen",
        "rt_ht_model": "&((DualRuntimeStatus_s *)0)->yaw_ht_model_confirmed",
        "rt_ext_owner": "&((DualRuntimeStatus_s *)0)->yaw_external_owner",
        # GimbalImuStatus_s
        "imu_att_roll": "&((GimbalImuStatus_s *)0)->attitude.roll_rad",
        "imu_att_pitch": "&((GimbalImuStatus_s *)0)->attitude.pitch_rad",
        "imu_att_yaw": "&((GimbalImuStatus_s *)0)->attitude.yaw_rad",
        "imu_att_cal": "&((GimbalImuStatus_s *)0)->attitude.calibration_count",
        "imu_att_fault": "&((GimbalImuStatus_s *)0)->attitude.fault",
        "imu_att_state": "&((GimbalImuStatus_s *)0)->attitude.state",
        "imu_att_valid": "&((GimbalImuStatus_s *)0)->attitude.valid",
        "imu_sensor_state": "&((GimbalImuStatus_s *)0)->sensor_state",
        "imu_sensor_fault": "&((GimbalImuStatus_s *)0)->sensor_fault",
        "imu_ctrl_valid": "&((GimbalImuStatus_s *)0)->valid_for_control",
    }
    args = ["arm-none-eabi-gdb", "-batch"]
    for name, expr in exprs.items():
        args += ["-ex", f"printf \"SYM {name}=0x%lx\\n\", (unsigned long)({expr})"]
    args.append(str(elf))
    out = subprocess.check_output(args, stderr=subprocess.STDOUT, text=True)
    layout: Dict[str, int] = {}
    for line in out.splitlines():
        m = re.match(r"SYM\s+(\w+)=(0x[0-9a-fA-F]+)", line)
        if m:
            layout[m.group(1)] = int(m.group(2), 16)
    missing = set(exprs) - set(layout)
    if missing:
        raise RuntimeError(f"ELF 缺少符号/字段偏移: {sorted(missing)}\n{out}")
    return layout


def words_to_bytes(words: List[int]) -> bytes:
    return struct.pack(f"<{len(words)}I", *words)


def parse_hex_words(text: str) -> List[int]:
    return [int(x, 16) for x in re.findall(r"0x[0-9a-fA-F]+", text)]


def read_swd_samples(openocd: str, layout: Dict[str, int], duration: float) -> Tuple[Dict[str, bytes], Dict[str, bytes], str]:
    sleep_ms = max(100, int(round(duration * 1000)))
    blocks = {
        "ft": (layout["step_ft"], 32),          # 128 B
        "rc": (layout["step_rc"], 42),          # 168 B
        "fb": (layout["step_fb"], 32),          # 128 B
        "rt": (layout["step_gb"] + layout["gb_rt"], 322),   # 1288 B
        "imu": (layout["step_gb"] + layout["gb_imu"], 44),  # 176 B
        "trk": (layout["trk_imu"], 30),         # 6 * 20 B = 120 B (imu, yaw, pitch, feeder, w0..w2, remote? read separately)
        "trk_rc": (layout["trk_remote"], 5),    # 20 B
        "ht": (layout["ht_ovf"], 4),            # ovf, rej, tx, rx
        "dm": (layout["dm_rej"], 3),            # rej, tx, rx
        "can1": (FDCAN1_ECR_ADDR, 2),
        "can2": (FDCAN2_ECR_ADDR, 2),
    }

    def read_cmds(tag: str) -> str:
        lines = []
        for name, (addr, nwords) in blocks.items():
            # Split very large blocks for OpenOCD HID comfort
            if nwords <= 64:
                lines.append(f'echo "{tag}_{name}: [stm32h7x.cpu0 read_memory {hex(addr)} 32 {nwords}]"')
            else:
                chunk_idx = 0
                off = 0
                while off < nwords:
                    cnt = min(64, nwords - off)
                    lines.append(f'echo "{tag}_{name}_{chunk_idx}: [stm32h7x.cpu0 read_memory {hex(addr + off * 4)} 32 {cnt}]"')
                    off += cnt
                    chunk_idx += 1
        return "\n".join(lines)

    tcl = f"init\n{read_cmds('S0')}\nsleep {sleep_ms}\n{read_cmds('S1')}\nshutdown\n"
    cmd = [
        openocd,
        "-f", "interface/cmsis-dap.cfg",
        "-c", "cmsis_dap_backend hid",
        "-c", "cmsis_dap_vid_pid 0x303a 0x40ff",
        "-c", "transport select swd",
        "-c", "adapter speed 1000",
        "-f", "target/stm32h7x.cfg",
        "-c", tcl,
    ]
    out = subprocess.check_output(cmd, stderr=subprocess.STDOUT, text=True)

    def extract(tag: str) -> Dict[str, bytes]:
        data: Dict[str, bytes] = {}
        for name, (_, nwords) in blocks.items():
            if nwords <= 64:
                m = re.search(rf"^{tag}_{name}:\s*(.*)$", out, re.M)
                if not m:
                    raise RuntimeError(f"OpenOCD 未返回 {tag}_{name}\n{out}")
                words = parse_hex_words(m.group(1))
            else:
                words = []
                chunk_idx = 0
                while len(words) < nwords:
                    m = re.search(rf"^{tag}_{name}_{chunk_idx}:\s*(.*)$", out, re.M)
                    if not m:
                        raise RuntimeError(f"OpenOCD 未返回 {tag}_{name}_{chunk_idx}\n{out}")
                    words.extend(parse_hex_words(m.group(1)))
                    chunk_idx += 1
            if len(words) != nwords:
                raise RuntimeError(f"{tag}_{name} 长度不匹配: 期望 {nwords} 实得 {len(words)}")
            data[name] = words_to_bytes(words)
        return data

    return extract("S0"), extract("S1"), out


def capture_swd(openocd: str, elf: Path, duration: float, show_raw: bool) -> int:
    if not elf.exists():
        print(f"[ERR] 找不到 ELF 文件: {elf}", file=sys.stderr)
        return 2
    layout = resolve_elf_layout(elf)
    s0, s1, raw_out = read_swd_samples(openocd, layout, duration)
    if show_raw:
        print(raw_out)

    issues: List[str] = []

    def u8(buf: bytes, off: int) -> int:
        return buf[off]

    def i16(buf: bytes, off: int) -> int:
        return struct.unpack_from("<h", buf, off)[0]

    def i32(buf: bytes, off: int) -> int:
        return struct.unpack_from("<i", buf, off)[0]

    def u32(buf: bytes, off: int) -> int:
        return struct.unpack_from("<I", buf, off)[0]

    def f32(buf: bytes, off: int) -> float:
        return struct.unpack_from("<f", buf, off)[0]

    def f64(buf: bytes, off: int) -> float:
        return struct.unpack_from("<d", buf, off)[0]

    # Remote
    rc0, rc1 = s0["rc"], s1["rc"]
    rc_online = bool(u8(rc1, layout["rc_online"]))
    s1_v, s2_v = u8(rc1, layout["rc_s1"]), u8(rc1, layout["rc_s2"])
    uerr0, uerr1 = u32(rc0, layout["rc_uart_err"]), u32(rc1, layout["rc_uart_err"])
    uovf0, uovf1 = u32(rc0, layout["rc_uart_ovf"]), u32(rc1, layout["rc_uart_ovf"])
    rfr0, rfr1 = u32(rc0, layout["rc_frames"]), u32(rc1, layout["rc_frames"])
    trk_rc_drops = u32(s1["trk_rc"], 4)
    if not rc_online:
        issues.append("遥控离线")
    elif uerr1 > uerr0 or uovf1 > uovf0:
        issues.append("遥控串口新增错")
    print(f"[遥控]  {'正常' if rc_online and uerr1 == uerr0 and uovf1 == uovf0 else '异常':4s} "
          f"S1={S1_NAMES.get(s1_v, s1_v)} S2={S2_NAMES.get(s2_v, s2_v)} | "
          f"+{rfr1 - rfr0}帧/{duration:.1f}s 串口错={uerr1}(+{uerr1 - uerr0}) 溢出={uovf1}(+{uovf1 - uovf0}) 历史掉线={trk_rc_drops}")

    # Friction wheels
    ft = s1["ft"]
    online_mask = u8(ft, layout["ft_online_mask"])
    en_mask = u8(ft, layout["ft_enabled_mask"])
    ft_fault = u32(ft, layout["ft_fault"])
    ft_rearm = u8(ft, layout["ft_rearm"])
    for idx in range(3):
        fb_off = layout["ft_fb0"] + idx * layout["ft_fb_sz"]
        rpm = f32(ft, fb_off)
        iq = i16(ft, fb_off + 4)
        temp_c = u8(ft, fb_off + 6)
        valid = u8(ft, fb_off + 7)
        target = f32(ft, layout["ft_req_rpm0"] + idx * 4)
        is_on = bool(online_mask & (1 << idx)) and bool(valid)
        if not is_on:
            issues.append(f"F{idx + 1}掉线")
        print(f"[F{idx + 1}]    {'正常' if is_on else '掉线':4s} CAN1/ID{idx + 1} {rpm:6.0f} RPM (目标{target:.0f}) {temp_c}℃ iq={iq}")
    if ft_fault != 0:
        print(f"[摩擦锁] fault=0x{ft_fault:x} enabled=0x{en_mask:x} rearm={ft_rearm}")
        issues.append(f"摩擦轮故障0x{ft_fault:x}")

    # Feeder
    fb0, fb1 = s0["fb"], s1["fb"]
    fb_avail = bool(u8(fb1, layout["fb_avail"]))
    fb_have = bool(u8(fb1, layout["fb_have_fb"]))
    fb_st = u8(fb1, layout["fb_state"])
    fb_flt = u32(fb1, layout["fb_fault"])
    fb_dflt = u32(fb1, layout["fb_drive_fault"])
    fb_deg = f64(fb1, layout["fb_angle"]) * (180.0 / math.pi)
    fb_temp = f32(fb1, layout["fb_temp"])
    fb_drx = u32(fb1, layout["fb_rx"]) - u32(fb0, layout["fb_rx"])
    fb_ok = (fb_avail and fb_have and fb_dflt == 0 and fb_drx > 0)
    if not fb_ok:
        issues.append("拨盘异常")
    fb_lbl = ("正常" if fb_flt == 0 else "正常(待解锁)") if fb_ok else "异常"
    print(f"[拨盘]  {fb_lbl:10s} CAN1/ID0 {FEEDER_STATE_NAMES.get(fb_st, fb_st)} {fb_deg:.1f}° {fb_temp:.0f}℃ | +{fb_drx}帧/{duration:.1f}s fault=0x{fb_flt:x}/0x{fb_dflt:x}")

    # Pitch (index 1 in DualRuntimeStatus_s arrays)
    rt0, rt1 = s0["rt"], s1["rt"]
    p_state = u8(rt1, layout["rt_drive_state"] + 1)
    p_fault = u32(rt1, layout["rt_drive_fault"] + 4)
    p_moff = layout["rt_motor"] + layout["rt_motor_sz"]
    p_on = bool(u8(rt1, p_moff + layout["dm_on"]))
    p_mos = u8(rt1, p_moff + layout["dm_mos_temp"])
    p_rot = u8(rt1, p_moff + layout["dm_rotor_temp"])
    p_deg = f32(rt1, layout["rt_mech"] + 4) * (180.0 / math.pi)
    p_dfbcnt = u32(rt1, layout["rt_fbcnt"] + 4) - u32(rt0, layout["rt_fbcnt"] + 4)
    dm0 = struct.unpack_from("<3I", s0["dm"], 0)
    dm1 = struct.unpack_from("<3I", s1["dm"], 0)
    p_ok = (p_fault == 0 and p_state in (3, 4, 5, 6) and p_dfbcnt > 0)
    if not p_ok:
        issues.append("Pitch异常")
    p_lbl = ("正常(闭环)" if p_on else "正常(待机)") if p_ok else "异常"
    print(f"[Pitch] {p_lbl:8s} CAN2/0x04 {DM_STAGE_NAMES.get(p_state, p_state)} {p_deg:.1f}° temp={p_mos}/{p_rot}℃ | dm_rx+{dm1[2] - dm0[2]} dm_tx+{dm1[1] - dm0[1]} rej+{dm1[0] - dm0[0]} fault=0x{p_fault:x}")

    # Yaw (HT5036)
    ht0 = struct.unpack_from("<4I", s0["ht"], 0)  # ovf, rej, tx, rx
    ht1 = struct.unpack_from("<4I", s1["ht"], 0)
    ext_owner = bool(u8(rt1, layout["rt_ext_owner"]))
    y_state = u8(rt1, layout["rt_ht_state"])
    y_fault = u32(rt1, layout["rt_ht_fault"])
    y_seen = bool(u8(rt1, layout["rt_ht_seen"]))
    y_model = bool(u8(rt1, layout["rt_ht_model"]))
    hm_off = layout["rt_ht_motor"]
    y_mode = u8(rt1, hm_off + 1)
    y_fc = u8(rt1, hm_off + 2)
    y_pos0 = i32(rt0, hm_off + 4)
    y_pos1 = i32(rt1, hm_off + 4)
    y_deg = f32(rt1, layout["rt_mech"]) * (180.0 / math.pi)
    dtx, drx = ht1[2] - ht0[2], ht1[3] - ht0[3]
    dovf, drej = ht1[0] - ht0[0], ht1[1] - ht0[1]
    if ext_owner:
        y_ok = y_seen and y_fc == 0 and drx > 0 and dovf == 0 and drej == 0
        mon_lbl = "仅监测不控制(被动监听)" if (dtx == 0 and drx > 0) else "仅监测不控制(10Hz查询)"
        if not y_ok:
            issues.append("Yaw(HT5036)异常")
        print(f"[Yaw]   {'正常' if y_ok else '异常':4s} CAN2/HT1 {mon_lbl} {y_deg:.2f}° pos={y_pos1}(Δ{y_pos1 - y_pos0:+d}) mode=0x{y_mode:x} | tx+{dtx} rx+{drx} rej+{drej} ovf+{dovf} fc=0x{y_fc:x}")
    else:
        y_ok = y_seen and y_model and y_fault == 0 and y_fc == 0 and drx > 0 and dovf == 0 and drej == 0
        if not y_ok:
            issues.append("Yaw(HT5036)异常")
        print(f"[Yaw]   {'正常' if y_ok else '异常':4s} CAN2/HT1 {HT_STAGE_NAMES.get(y_state, y_state)} model={int(y_model)} {y_deg:.2f}° pos={y_pos1}(Δ{y_pos1 - y_pos0:+d}) mode=0x{y_mode:x} | tx+{dtx} rx+{drx} rej+{drej} ovf+{dovf} fault=0x{y_fault:x} fc=0x{y_fc:x}")

    # IMU
    imu = s1["imu"]
    imu_roll = f32(imu, layout["imu_att_roll"]) * (180.0 / math.pi)
    imu_pitch = f32(imu, layout["imu_att_pitch"]) * (180.0 / math.pi)
    imu_yaw = f32(imu, layout["imu_att_yaw"]) * (180.0 / math.pi)
    imu_cal = u32(imu, layout["imu_att_cal"])
    imu_af = u32(imu, layout["imu_att_fault"])
    imu_ast = u8(imu, layout["imu_att_state"])
    imu_sf = u32(imu, layout["imu_sensor_fault"])
    imu_sst = u8(imu, layout["imu_sensor_state"])
    imu_ok = (imu_sst == 5 and imu_sf == 0 and imu_ast == 1 and imu_af == 0)
    if not imu_ok:
        issues.append("IMU异常")
    print(f"[IMU]   {'正常' if imu_ok else '异常':4s} BMI088 {SENSOR_STATE_NAMES.get(imu_sst, imu_sst)}/{ATTITUDE_STATE_NAMES.get(imu_ast, imu_ast)} R={imu_roll:.1f}° P={imu_pitch:.1f}° Y={imu_yaw:.1f}° cal={imu_cal} fault=0x{imu_sf:x}/0x{imu_af:x}")

    # CAN1 / CAN2 registers
    c1_ecr, c1_psr = struct.unpack_from("<2I", s1["can1"], 0)
    c2_ecr, c2_psr = struct.unpack_from("<2I", s1["can2"], 0)
    c1_txt, c1_bad = format_bus_status("CAN1", decode_fdcan_regs(c1_ecr, c1_psr))
    c2_txt, c2_bad = format_bus_status("CAN2", decode_fdcan_regs(c2_ecr, c2_psr))
    if c1_bad:
        issues.append("CAN1总线故障")
    if c2_bad:
        issues.append("CAN2总线故障")
    print(f"[总线]  {c1_txt}  {c2_txt}")

    return print_footer(issues)


def find_mcu_usb_ports() -> List[str]:
    """Return /dev/ttyACM* ports, excluding debug probes (e.g. PowerDebugger)."""
    skip_tokens = ("powerdebugger", "cmsis-dap", "daplink", "st-link", "stlink", "jlink")
    ports: List[str] = []
    for port in sorted(glob.glob("/dev/ttyACM*")):
        name = Path(port).name
        meta = ""
        for rel in ("device/../product", "device/interface", "device/../manufacturer"):
            p = Path("/sys/class/tty") / name / rel
            if p.exists():
                try:
                    meta += " " + p.read_text(encoding="utf-8", errors="ignore").strip().lower()
                except OSError:
                    pass
        if any(tok in meta for tok in skip_tokens):
            continue
        ports.append(port)
    return ports


def main() -> int:
    ap = argparse.ArgumentParser(description="DM-MC02 一键全硬件体检脚本 (USB / 蓝牙 / SWD 自动切换)")
    ap.add_argument("--mode", choices=["auto", "usb", "bt", "swd"], default="auto", help="通信方式 (默认 auto)")
    ap.add_argument("--duration", type=float, default=3.0, help="稳定性对比采样时长，单位秒 (默认 3.0)")
    ap.add_argument("--elf", type=Path, default=DEFAULT_ELF, help="SWD 模式解析符号偏移用的 ELF")
    ap.add_argument("--bt-mac", default=DEFAULT_BT_MAC, help=f"蓝牙 MAC (默认 {DEFAULT_BT_MAC})")
    ap.add_argument("--openocd", default=DEFAULT_OPENOCD, help="OpenOCD 可执行文件路径")
    ap.add_argument("--reset-counters", action="store_true", help="USB/蓝牙模式下先发 hw reset 清计数")
    ap.add_argument("--raw", action="store_true", help="输出原始文本/寄存器内容")
    args = ap.parse_args()

    order = [args.mode] if args.mode != "auto" else ["usb", "bt", "swd"]
    errors: List[str] = []

    for mode in order:
        if mode == "usb":
            ports = find_mcu_usb_ports()
            if not ports:
                errors.append("usb: 未检测到 DM-MC02 USB CDC 串口 (已跳过调试器串口)")
                continue
            try:
                link = UsbSerialLink(ports[0])
            except Exception as exc:
                errors.append(f"usb({ports[0]}): {exc}")
                continue
            try:
                if args.mode == "auto":
                    probe = link.send_and_read("ping\n", 0.15, 0.15)
                    if "[pong]" not in probe:
                        errors.append(f"usb({ports[0]}): 未响应文本控制台(可能正运行 MiniPC 二进制视觉协议)")
                        continue
                print_header(f"USB {ports[0]}", args.duration)
                return capture_console(link, args.reset_counters, args.duration, args.raw)
            finally:
                link.close()

        elif mode == "bt":
            try:
                link = BtLink(args.bt_mac)
            except Exception as exc:
                errors.append(f"bt({args.bt_mac}): {exc}")
                continue
            try:
                print_header(f"蓝牙 {args.bt_mac}", args.duration)
                return capture_console(link, args.reset_counters, args.duration, args.raw)
            finally:
                link.close()

        elif mode == "swd":
            if not Path(args.openocd).exists():
                errors.append(f"swd: 找不到 {args.openocd}")
                continue
            try:
                print_header(f"SWD {args.elf.name}", args.duration)
                return capture_swd(args.openocd, args.elf, args.duration, args.raw)
            except Exception as exc:
                errors.append(f"swd: {exc}")
                continue

    print("[ERR] 所有检测通道均不可用:", file=sys.stderr)
    for err in errors:
        print("  -", err, file=sys.stderr)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
