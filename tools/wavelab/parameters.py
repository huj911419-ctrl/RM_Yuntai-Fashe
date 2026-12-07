"""Strict USB parameter client; RAM transactions only, no actuator commands.

One caller owns the transport. Any protocol error poisons the connection. COMMIT is
never retried: missing acknowledgement/readback means outcome unknown.
"""
from __future__ import annotations

import math
import re
import secrets
import struct
import time
import zlib
from dataclasses import dataclass
from functools import wraps


FIELDS = {
    "friction": [("ramp_rpm_s", "rpm/s", 1., 2000.)] + [
        (f"f{wheel}.{name}", unit, low, high)
        for wheel in (1, 2, 3)
        for name, unit, low, high in (
            ("kp", "raw/(deg/s)", 0., 100.),
            ("ki", "raw/deg", 0., 1000.),
            ("kd", "raw/(deg/s²)", 0., 1.),
            ("current_limit", "C620 raw", 1., 16384.))],
    "gimbal": [(f"{axis}.{name}", unit, low, high)
               for axis in ("yaw", "pitch")
               for name, unit, low, high in (
                   ("k_position", "N·m/rad", 0., 10000.),
                   ("k_velocity", "N·m·s/rad", 0., 10000.),
                   ("k_integral", "N·m/(rad·s)", 0., 10000.))],
}
PROFILES = {"friction_bench": "friction", "gimbal_dual": "gimbal"}


class ProtocolError(ValueError):
    pass


class OutcomeUnknown(ProtocolError):
    pass


def bits_of(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ProtocolError("参数必须为数值")
    try:
        data = struct.pack("<f", value)
    except (OverflowError, struct.error) as error:
        raise ProtocolError("参数超出 float32 范围") from error
    rounded = struct.unpack("<f", data)[0]
    if not math.isfinite(rounded) or (value != 0 and rounded == 0):
        raise ProtocolError("拒绝 NaN、Inf 和非零下溢")
    return struct.unpack("<I", data)[0]


def values_of(bits):
    values = []
    for word in bits:
        if type(word) is not int or not 0 <= word <= 0xffffffff:
            raise ProtocolError("float32 位字段无效")
        value = struct.unpack("<f", struct.pack("<I", word))[0]
        if not math.isfinite(value):
            raise ProtocolError("设备参数含非有限值")
        values.append(value)
    return values


def crc_of(bits):
    return zlib.crc32(b"".join(struct.pack("<I", b) for b in bits))


def candidate_bits(profile, values):
    fields = FIELDS[profile]
    if len(values) != len(fields):
        raise ProtocolError("必须提交完整参数组")
    bits = [bits_of(v) for v in values]
    for value, (name, _, low, high) in zip(values_of(bits), fields):
        if value < low or (high is not None and value > high):
            raise ProtocolError(f"{name} 超出协议数值范围；这不是实机安全范围")
        if profile == "gimbal" and not name.endswith(".k_integral") and value <= 0:
            raise ProtocolError(f"{name} 必须大于零")
    return bits


@dataclass(frozen=True)
class Snapshot:
    profile: str
    firmware: str
    uid: str
    revision: int
    bits: tuple[int, ...]

    @property
    def values(self):
        return values_of(self.bits)

    def document(self):
        return {"format": "fashejigou-wavelab-parameters/1", "profile": self.profile,
                "firmware": self.firmware, "uid": self.uid, "revision": self.revision,
                "storage": "RAM", "bits": list(self.bits),
                "values": {f[0]: v for f, v in zip(FIELDS[self.profile], self.values)},
                "crc32": f"{crc_of(self.bits):08x}"}


def fields_of(line, prefix):
    if not line.startswith(prefix + " "):
        raise ProtocolError(f"响应类型不符：{line}")
    fields = {}
    for token in line[len(prefix) + 1:].split():
        if "=" not in token:
            raise ProtocolError("响应字段格式错误")
        key, value = token.split("=", 1)
        if not key or key in fields or not value:
            raise ProtocolError("响应含重复或空字段")
        fields[key] = value
    return fields


def uint(value, maximum=0xffffffff):
    if not isinstance(value, str) or not re.fullmatch(r"[0-9]{1,10}", value):
        raise ProtocolError("无效无符号整数")
    result = int(value)
    if result > maximum:
        raise ProtocolError("整数超出范围")
    return result


def hexword(value):
    if not isinstance(value, str) or not re.fullmatch(r"[0-9a-fA-F]{8}", value):
        raise ProtocolError("无效32位十六进制字段")
    return int(value, 16)


def _poison_on_error(method):
    """Do not reuse a stream after rejected, malformed or incomplete evidence."""
    @wraps(method)
    def guarded(self, *args, **kwargs):
        if self.poisoned:
            raise ProtocolError("连接结果不明，必须关闭并重新读取")
        try:
            return method(self, *args, **kwargs)
        except Exception:
            self.poisoned = True
            raise
    return guarded


class ParameterClient:
    def __init__(self, device, profile, *, timeout=3., emit=lambda line: None,
                 clock=time.monotonic):
        if profile not in FIELDS or not math.isfinite(timeout) or not .1 <= timeout <= 10:
            raise ValueError("无效 profile/timeout")
        self.device, self.profile = device, profile
        self.timeout, self.emit, self.clock = timeout, emit, clock
        self.buffer = bytearray()
        self.poisoned = False
        self.firmware = self.uid = None

    def _write(self, command):
        if self.poisoned:
            raise ProtocolError("连接结果不明，必须关闭并重新读取")
        payload = (command + "\n").encode("ascii")
        self.emit("TX " + command)
        try:
            if self.device.write(payload) != len(payload):
                raise ProtocolError("命令未完整发送")
        except Exception:
            self.poisoned = True
            raise

    def _line(self, deadline):
        try:
            while self.clock() < deadline:
                if b"\n" in self.buffer:
                    line, _, rest = self.buffer.partition(b"\n")
                    self.buffer = bytearray(rest)
                    text = line.rstrip(b"\r").decode("utf-8", errors="strict")
                    self.emit("RX " + text)
                    return text
                chunk = self.device.read(512)
                self.buffer.extend(chunk)
                if len(self.buffer) > 32768:
                    raise ProtocolError("响应超过长度上限")
            raise ProtocolError("设备响应超时")
        except Exception:
            self.poisoned = True
            raise

    @_poison_on_error
    def _until(self, prefix, deadline=None):
        deadline = self.clock() + self.timeout if deadline is None else deadline
        while True:
            line = self._line(deadline)
            if line.startswith("PARAM ERROR") or line.startswith("[BUSY]"):
                raise ProtocolError(line)
            if line.startswith(prefix):
                return line
            if line.startswith("PARAM "):
                raise ProtocolError("不匹配的参数响应：" + line)
            if self.firmware is not None and line.startswith("[firmware]"):
                self.poisoned = True
                raise ProtocolError("会话中固件重新报告身份；停止事务并重新连接")

    @_poison_on_error
    def _quiet(self):
        """Drain version/help tails before the console accepts the next command."""
        deadline = self.clock() + self.timeout
        idle = self.clock()
        while self.clock() < deadline:
            chunk = self.device.read(512)
            if chunk:
                idle = self.clock()
                self.buffer.extend(chunk)
            while b"\n" in self.buffer:
                raw, _, rest = self.buffer.partition(b"\n")
                self.buffer = bytearray(rest)
                line = raw.rstrip(b"\r").decode("utf-8")
                self.emit("RX " + line)
                if line.startswith("PARAM ") or line.startswith("[firmware]"):
                    raise ProtocolError("意外的延迟响应或设备重启")
            if len(self.buffer) > 32768:
                raise ProtocolError("响应过长")
            if not chunk and self.clock() - idle >= .06:
                if self.buffer:
                    raise ProtocolError("残缺诊断行")
                return
            if not chunk:
                time.sleep(.005)
        raise ProtocolError("诊断输出未排空")

    @_poison_on_error
    def connect(self):
        """Establish a command boundary, identify app AND MCU, never select a port."""
        self._write("\x18")
        self._write("stream off")
        self._until("[OK] stream=0")
        self._quiet()
        self._write("version")
        banner = self._until("[firmware]")
        match = re.search(r"\bprofile=([^ ]+)", banner)
        if not match or PROFILES.get(match[1]) != self.profile:
            self.poisoned = True
            raise ProtocolError("固件身份不匹配，拒绝参数访问：" + banner)
        self.firmware = banner
        self._quiet()
        self._write("status raw")
        deadline = self.clock() + self.timeout
        found_uid = None
        report_sequence = None
        firmware_profile = match[1]
        while True:
            line = self._line(deadline)
            if line.startswith(("[BUSY]", "[firmware]", "PARAM ")):
                raise ProtocolError("身份读取被打断；重新连接")
            if line.startswith("=== status"):
                header = re.fullmatch(r"=== status #([0-9]{1,10}) profile=([^ ]+) uptime_ms=([0-9]{1,10}) ===", line)
                if header is None or report_sequence is not None or header[2] != firmware_profile:
                    raise ProtocolError("状态报告头无效、重复或固件身份不符")
                report_sequence = uint(header[1])
                uint(header[3])
            if line.startswith("[board]"):
                board = fields_of(line, "[board]")
                uid = board.get("uid", "")
                if report_sequence is None or found_uid is not None or not re.fullmatch(r"[0-9a-fA-F]{8}(?:-[0-9a-fA-F]{8}){2}", uid):
                    raise ProtocolError("MCU 身份缺失、无效、重复或位于状态报告外")
                found_uid = uid.lower()
            if line.startswith("=== end"):
                footer = re.fullmatch(r"=== end #([0-9]{1,10}) complete=1 ===", line)
                if footer is None or report_sequence is None or uint(footer[1]) != report_sequence or not found_uid:
                    raise ProtocolError("无法取得完整 MCU 身份；需启用板级诊断")
                break
        self.uid = found_uid
        self._write("param info")
        info = fields_of(self._until("PARAM INFO"), "PARAM INFO")
        expected_profile = "gimbal_lqr" if self.profile == "gimbal" else self.profile
        if info.get("schema") != "1" or info.get("profile") != expected_profile or \
                uint(info.get("count")) != len(FIELDS[self.profile]) or info.get("storage") != "RAM":
            raise ProtocolError("参数协议/字段数量/存储类型不匹配")
        return info

    @_poison_on_error
    def read(self):
        if self.uid is None:
            raise ProtocolError("先验证设备身份")
        self._write("param read")
        deadline = self.clock() + self.timeout
        header = fields_of(self._until("PARAM SNAP", deadline), "PARAM SNAP")
        revision, count = uint(header.get("revision")), uint(header.get("count"))
        crc = hexword(header.get("crc"))
        if count != len(FIELDS[self.profile]):
            raise ProtocolError("参数数量不符")
        words = []
        for index in range(count):
            row = fields_of(self._until("PARAM VALUE", deadline), "PARAM VALUE")
            if uint(row.get("index")) != index:
                raise ProtocolError("快照字段遗漏、重复或乱序")
            words.append(hexword(row.get("bits")))
        tail = fields_of(self._until("PARAM END", deadline), "PARAM END")
        if uint(tail.get("revision")) != revision or hexword(tail.get("crc")) != crc or crc_of(words) != crc:
            raise ProtocolError("快照版本或 CRC 不一致")
        values_of(words)
        return Snapshot(self.profile, self.firmware, self.uid, revision, tuple(words))

    @_poison_on_error
    def _ack(self, kind, token, expected, *, index=None):
        response = fields_of(self._until("PARAM " + kind), "PARAM " + kind)
        if uint(response.get("token")) != token or response.get("result") != expected or \
                (index is not None and uint(response.get("index")) != index):
            raise ProtocolError("事务回执不匹配")
        return response

    @_poison_on_error
    def apply(self, baseline, values):
        """Write once, await APPLIED, then compare all bits; no STOP/RUN/retries."""
        bits = candidate_bits(self.profile, values)
        if baseline.profile != self.profile or baseline.uid != self.uid or baseline.firmware != self.firmware:
            raise ProtocolError("基线属于另一设备或固件")
        current = self.read()
        if current != baseline:
            raise ProtocolError("基线已变化，请重新读取并审阅参数")
        if tuple(bits) == current.bits:
            return current
        token = secrets.randbelow(0xffffffff) + 1
        self._write(f"param begin {token} {baseline.revision} {crc_of(bits):08x}")
        self._ack("BEGIN", token, "STAGING")
        for index, word in enumerate(bits):
            self._write(f"param field {token} {index} {word:08x}")
            self._ack("FIELD", token, "OK", index=index)
        # Any error once COMMIT may have been sent is an unknown outcome.
        try:
            self._write(f"param commit {token}")
            self._ack("COMMIT", token, "QUEUED")
            deadline = self.clock() + self.timeout
            while self.clock() < deadline:
                self._write(f"param state {token}")
                result = fields_of(self._until("PARAM STATE", deadline), "PARAM STATE")
                if uint(result.get("token")) != token:
                    raise ProtocolError("查询事务不匹配")
                if result.get("result") == "APPLIED":
                    applied_revision = uint(result.get("revision"))
                    if applied_revision != baseline.revision + 1:
                        raise ProtocolError("应用修订号不连续")
                    break
                if result.get("result") != "QUEUED":
                    raise ProtocolError("事务未应用：" + result.get("result", "UNKNOWN"))
                time.sleep(.02)
            else:
                raise ProtocolError("仅确认排队，未确认应用")
            readback = self.read()
            if readback.revision != applied_revision or readback.bits != tuple(bits):
                raise ProtocolError("实际读回不匹配")
            return readback
        except Exception as error:
            self.poisoned = True
            raise OutcomeUnknown(f"提交结果未确认，禁止自动重发；关闭后重新读取。原因：{error}") from error
