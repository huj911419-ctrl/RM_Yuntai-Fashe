#!/usr/bin/env python3
"""Offline unit and mocked end-to-end tests for tools/friction/wheel_tuner.py."""

from __future__ import annotations

import json
import math
from pathlib import Path
import shutil
import struct
import sys
import tempfile
import unittest
from unittest import mock

TOOLS_DIR = Path(__file__).resolve().parents[2] / "tools" / "friction"
sys.path.insert(0, str(TOOLS_DIR))

import wheel_tuner as wt  # noqa: E402


SAMPLE_CONFIG_H = """#ifndef FRICTION_CONFIG_H
#define FRICTION_CONFIG_H

/* Keep unrelated comments intact. */
#ifndef FRICTION_MOTOR_CONFIGS
#define FRICTION_MOTOR_CONFIGS { \\
    {.can_bus = 1, .id = 1, .direction = 1, .kp = 2.40f, .ki = 0.30f, .current_limit = 14000.0f}, \\
    {.can_bus = 1, .id = 2, .direction = 1, .kp = 3.20f, .ki = 0.30f, .current_limit = 14000.0f}, \\
    {.can_bus = 1, .id = 3, .direction = 1, .kp = 4.00f, .ki = 0.60f, .current_limit = 14000.0f}  \\
}
#endif

#define FRICTION_CONTROL_CONFIG { .max_rpm = 7500.0f }
#endif
"""


class FakeClock:
    def __init__(self, start_s: float = 100.0) -> None:
        self.now_s = start_s
        self.on_advance = None

    def monotonic(self) -> float:
        return self.now_s

    def sleep(self, dt: float) -> None:
        dt = max(0.0, dt)
        self.now_s += dt
        if self.on_advance is not None:
            self.on_advance(dt)


class MockBoardTransport:
    """Simulates friction_bench serial console + 1st-order wheel dynamics on `set`."""

    def __init__(
        self,
        clock: FakeClock,
        alphas: tuple[float, float, float] = (5.0, 2.5, 4.0),
        reverse_wheels: set[int] | None = None,
        stall_wheels: set[int] | None = None,
    ) -> None:
        self.clock = clock
        self.clock.on_advance = self._step_physics
        self.alphas = list(alphas)
        self.reverse_wheels = reverse_wheels or set()
        self.stall_wheels = stall_wheels or set()
        self.out_lines: list[str] = []
        self.history: list[str] = []

        self.source = "REMOTE"
        self.ramp_rpm_s = 2000.0
        self.pids = [
            [2.4, 0.3, 0.0, 14000.0],
            [3.2, 0.3, 0.0, 14000.0],
            [4.0, 0.6, 0.0, 14000.0],
        ]
        self.revision = 1
        self.cmd_seq = 0
        self.flog_seq = 0
        self.mask = 0
        self.targets = [0.0, 0.0, 0.0]
        self.refs = [0.0, 0.0, 0.0]
        self.rpms = [0.0, 0.0, 0.0]
        self.win_min = [0.0, 0.0, 0.0]
        self.win_max = [0.0, 0.0, 0.0]
        self.win_iqpk = [0, 0, 0]
        self.win_sat = [0, 0, 0]
        self.win_samples = 0

    def _step_physics(self, total_dt: float) -> None:
        steps = max(1, int(round(total_dt / 0.01)))
        dt = total_dt / steps if steps > 0 else total_dt
        for _ in range(steps):
            for i in range(3):
                w = i + 1
                en = (self.mask & (1 << i)) != 0
                if en:
                    delta = self.targets[i] - self.refs[i]
                    step = self.ramp_rpm_s * dt
                    self.refs[i] += max(-step, min(step, delta))
                    kp, ki, _, lim = self.pids[i]
                    err = self.refs[i] - self.rpms[i]
                    iq_cmd = max(-lim, min(lim, (kp + 0.5 * ki) * err * 6.0 * 0.25 + 280.0))
                    if abs(iq_cmd) >= lim - 1.0:
                        self.win_sat[i] += max(1, int(dt * 1000))
                    self.win_iqpk[i] = max(self.win_iqpk[i], int(abs(iq_cmd)))
                    if w in self.stall_wheels:
                        self.rpms[i] = 0.0
                        self.win_iqpk[i] = max(self.win_iqpk[i], 9000)
                    else:
                        sign = -1.0 if w in self.reverse_wheels else 1.0
                        # Over-aggressive Kp adds synthetic chatter ripple.
                        ripple = max(0.0, (kp - 4.0) * 65.0) * (1.0 if (int(self.clock.now_s * 100) % 2 == 0) else -1.0)
                        accel = sign * self.alphas[i] * iq_cmd - math.copysign(320.0, self.rpms[i]) if abs(self.rpms[i]) >= 50.0 else sign * self.alphas[i] * iq_cmd
                        self.rpms[i] += accel * dt
                        if w not in self.reverse_wheels and abs(err) < 250.0 and kp >= 1.0:
                            self.rpms[i] = self.refs[i] + ripple
                else:
                    self.refs[i] = 0.0
                    if self.rpms[i] > 0:
                        self.rpms[i] = max(0.0, self.rpms[i] - 320.0 * dt)
                    elif self.rpms[i] < 0:
                        self.rpms[i] = min(0.0, self.rpms[i] + 320.0 * dt)
                self.win_min[i] = min(self.win_min[i], self.rpms[i])
                self.win_max[i] = max(self.win_max[i], self.rpms[i])
            self.win_samples += max(1, int(dt * 1000))

    def _reset_win(self) -> None:
        self.flog_seq = 0
        self.win_samples = 0
        for i in range(3):
            self.win_min[i] = self.rpms[i]
            self.win_max[i] = self.rpms[i]
            self.win_iqpk[i] = 0
            self.win_sat[i] = 0

    def send(self, text: str) -> None:
        for raw_cmd in text.splitlines():
            cmd = raw_cmd.strip()
            if not cmd:
                continue
            self.history.append(cmd)
            self._handle(cmd)

    def _handle(self, cmd: str) -> None:
        if cmd == "stream off":
            self.out_lines.append("[OK] stream=0")
        elif cmd == "stream on":
            self.out_lines.append("[OK] stream=1")
        elif cmd == "pitch status":
            self.out_lines.append("PITCH_CTRL,state=ACTIVE,en=1,usb_mode=0,target_mrad=403,torque_mNm=810,grav_mNm=1080,fault=0x0,active=0x0,dwell_ms=0,usb_off=0")
        elif cmd == "source usb":
            self.source = "USB"
            self.mask = 0
            self.out_lines.append("[OK] source=USB result=0")
            self.out_lines.append("FRSOURCE,1000,USB,0")
        elif cmd == "source remote":
            self.source = "REMOTE"
            self.mask = 0
            self.out_lines.append("[OK] source=REMOTE result=0")
        elif cmd == "off":
            self.mask = 0
            self.targets = [0.0, 0.0, 0.0]
            self.out_lines.append("[OK] friction off")
        elif cmd == "feed off":
            self.out_lines.append("[OK] QUEUED")
        elif cmd == "log 1":
            self.out_lines.append("[OK] log_mode=1")
        elif cmd == "flog reset":
            self._reset_win()
            self.out_lines.append("[OK] flog reset")
        elif cmd == "flog":
            self.flog_seq += 1
            ready_mask = 0
            for i in range(3):
                if (self.mask & (1 << i)) and abs(self.targets[i] - self.rpms[i]) <= max(20.0, 0.04 * abs(self.targets[i])):
                    ready_mask |= (1 << i)
            ms = int(self.clock.now_s * 1000)
            f1 = [
                "FLOG1", str(self.flog_seq), str(ms), str(max(1, self.win_samples)),
                "1", "1", "2", "0", str(int(max(self.targets))),
                "7", str(self.mask), str(ready_mask), "0",
                *(str(int(round(x))) for x in self.rpms),
                *(str(int(round(x))) for x in self.win_min),
                *(str(int(round(x))) for x in self.win_max),
                *(str(int(x)) for x in self.win_iqpk),
                *(str(int(x)) for x in self.win_sat),
            ]
            f2 = ["FLOG2", str(self.flog_seq), "1", "0", "0", "0", "0", "0", "25", "0", "0", "0", "2", "0", "403", "403", "1", "2", "900", "25"]
            self.out_lines.append(",".join(f1))
            self.out_lines.append(",".join(f2))
            for i in range(3):
                self.win_min[i] = self.rpms[i]
                self.win_max[i] = self.rpms[i]
                self.win_iqpk[i] = 0
                self.win_sat[i] = 0
            self.win_samples = 0
        elif cmd == "status detail":
            self.out_lines.extend([
                "-------- 摩擦轮详情 --------",
                "[F1反馈] 温度26℃；反馈年龄1 ms，允许50 ms。",
                "[F2反馈] 温度27℃；反馈年龄1 ms，允许50 ms。",
                "[F3反馈] 温度25℃；反馈年龄1 ms，允许50 ms。",
                "[CAN1] 已启动；发送错误计数0，接收错误计数0。",
                "--------------------------",
            ])
        elif cmd == "param read":
            vals = [self.ramp_rpm_s]
            for p in self.pids:
                vals.extend(p)
            crc = wt.param_crc32(vals)
            self.out_lines.append(f"PARAM SNAP revision={self.revision} count=13 crc={crc:08x}")
            for i, v in enumerate(vals):
                bits = struct.unpack("<I", struct.pack("<f", v))[0]
                self.out_lines.append(f"PARAM VALUE index={i} bits={bits:08x}")
            self.out_lines.append(f"PARAM END revision={self.revision} crc={crc:08x}")
        elif cmd.startswith("pid "):
            parts = cmd.split()
            w = int(parts[1]) - 1
            self.pids[w] = [float(parts[2]), float(parts[3]), float(parts[4]), float(parts[5])]
            self.revision += 1
            self.cmd_seq += 1
            self.out_lines.append("[OK] friction QUEUED")
            self.out_lines.append(f"FRCMD,{self.cmd_seq},{int(self.clock.now_s * 1000)},QUEUED,pid")
        elif cmd.startswith("set "):
            parts = cmd.split()
            self.mask = int(parts[1])
            self.targets = [float(parts[2]), float(parts[3]), float(parts[4])]
            self.out_lines.append("[OK] friction QUEUED")

    def poll_lines(self, wait_s: float = 0.02) -> list[str]:
        self.clock.sleep(wait_s)
        lines = list(self.out_lines)
        self.out_lines.clear()
        return lines

    def close(self) -> None:
        pass


class TestWheelTunerUnit(unittest.TestCase):
    def test_protocol_parsers_and_crc(self) -> None:
        f1 = wt.parse_flog1("FLOG1,3,17200,150,1,1,2,0,3500,7,1,1,0,3502,0,0,3488,0,0,3514,0,0,710,10,12,0,0,0")
        self.assertIsNotNone(f1)
        assert f1 is not None
        self.assertEqual(f1["seq"], 3)
        self.assertEqual(f1["rpm"], [3502, 0, 0])
        self.assertEqual(f1["iqpk"], [710, 10, 12])

        f2 = wt.parse_flog2("FLOG2,3,1,0,2,0,0,3100,25,0,0,0,2,0,400,401,1,2,810,25")
        self.assertIsNotNone(f2)
        assert f2 is not None
        self.assertEqual(f2["f_state"], 1)
        self.assertEqual(f2["p_state"], 2)

        vals = [2000.0, 2.4, 0.3, 0.0, 14000.0, 3.2, 0.3, 0.0, 14000.0, 4.0, 0.6, 0.0, 14000.0]
        crc = wt.param_crc32(vals)
        lines = [f"PARAM SNAP revision=5 count=13 crc={crc:08x}"]
        for i, v in enumerate(vals):
            bits = struct.unpack("<I", struct.pack("<f", v))[0]
            lines.append(f"PARAM VALUE index={i} bits={bits:08x}")
        lines.append(f"PARAM END revision=5 crc={crc:08x}")

        snap = wt.parse_param_snapshot(lines)
        self.assertIsNotNone(snap)
        assert snap is not None
        self.assertEqual(snap["revision"], 5)
        self.assertAlmostEqual(snap["values"][1], 2.4, places=5)

        bad_lines = list(lines)
        bad_lines[2] = "PARAM VALUE index=1 bits=00000000"
        self.assertIsNone(wt.parse_param_snapshot(bad_lines))

        detail = wt.parse_status_detail([
            "[F1反馈] 温度31℃；反馈年龄1 ms，允许50 ms。",
            "[F2反馈] 温度29℃；反馈年龄2 ms，允许50 ms。",
            "[CAN1] 已启动；发送错误计数0，接收错误计数0。",
        ])
        self.assertEqual(detail["temps"], {1: 31, 2: 29})
        self.assertEqual(detail["can"][1]["tec"], 0)

        pc = wt.parse_pitch_ctrl(["PITCH_CTRL,state=ACTIVE,en=1,usb_mode=0,target_mrad=400,torque_mNm=800,grav_mNm=990,fault=0x0,active=0x0,dwell_ms=0,usb_off=0"])
        self.assertEqual(pc["state"], "ACTIVE")

    def test_model_identification_and_baseline_scaling(self) -> None:
        # Heavy flywheel: low alpha ~ 1.5 -> larger Kp0 than light flywheel (alpha ~ 8.0)
        heavy_ramp = [
            {"ms": 1000, "samples": 150, "rpm": [2000, 0, 0], "iqpk": [1400, 0, 0]},
            {"ms": 1150, "samples": 150, "rpm": [2300, 0, 0], "iqpk": [1700, 0, 0]},
            {"ms": 1300, "samples": 150, "rpm": [2600, 0, 0], "iqpk": [1700, 0, 0]},
        ]
        coast = [
            {"ms": 2000, "samples": 150, "rpm": [4200, 0, 0]},
            {"ms": 2150, "samples": 150, "rpm": [4140, 0, 0]},
            {"ms": 2300, "samples": 150, "rpm": [4080, 0, 0]},
        ]
        m_heavy = wt.estimate_wheel_model(heavy_ramp, 250.0, 450.0, coast, 0)
        kp_heavy, ki_heavy = wt.compute_baseline_pid(m_heavy["alpha_rpm_s_per_raw"])

        light_ramp = [
            {"ms": 1000, "samples": 150, "rpm": [2000, 0, 0], "iqpk": [650, 0, 0]},
            {"ms": 1150, "samples": 150, "rpm": [2600, 0, 0], "iqpk": [850, 0, 0]},
            {"ms": 1300, "samples": 150, "rpm": [3200, 0, 0], "iqpk": [850, 0, 0]},
        ]
        m_light = wt.estimate_wheel_model(light_ramp, 200.0, 350.0, coast, 0)
        kp_light, _ = wt.compute_baseline_pid(m_light["alpha_rpm_s_per_raw"])

        self.assertGreater(m_light["alpha_rpm_s_per_raw"], m_heavy["alpha_rpm_s_per_raw"])
        self.assertGreater(kp_heavy, kp_light)
        self.assertGreater(ki_heavy, 0.0)

    def test_score_flog_trial_ranking(self) -> None:
        clean = [
            {"ms": 0, "samples": 150, "fault": 0, "ready_mask": 0, "rpm": [1500, 0, 0], "min_rpm": [0, 0, 0], "max_rpm": [1500, 0, 0], "iqpk": [2000, 0, 0], "sat_ms": [0, 0, 0]},
            {"ms": 200, "samples": 150, "fault": 0, "ready_mask": 1, "rpm": [3501, 0, 0], "min_rpm": [3490, 0, 0], "max_rpm": [3512, 0, 0], "iqpk": [420, 0, 0], "sat_ms": [0, 0, 0]},
            {"ms": 400, "samples": 150, "fault": 0, "ready_mask": 1, "rpm": [3500, 0, 0], "min_rpm": [3492, 0, 0], "max_rpm": [3510, 0, 0], "iqpk": [410, 0, 0], "sat_ms": [0, 0, 0]},
            {"ms": 600, "samples": 150, "fault": 0, "ready_mask": 1, "rpm": [3499, 0, 0], "min_rpm": [3491, 0, 0], "max_rpm": [3509, 0, 0], "iqpk": [405, 0, 0], "sat_ms": [0, 0, 0]},
            {"ms": 800, "samples": 150, "fault": 0, "ready_mask": 1, "rpm": [3500, 0, 0], "min_rpm": [3493, 0, 0], "max_rpm": [3510, 0, 0], "iqpk": [412, 0, 0], "sat_ms": [0, 0, 0]},
        ]
        oscillatory = [
            dict(x, min_rpm=[3390, 0, 0], max_rpm=[3620, 0, 0], iqpk=[1800, 0, 0]) if i > 0 else x
            for i, x in enumerate(clean)
        ]
        faulted = [dict(x, fault=4) if i == 2 else x for i, x in enumerate(clean)]

        s_clean = wt.score_flog_trial(clean, 0, 3500.0)
        s_osc = wt.score_flog_trial(oscillatory, 0, 3500.0)
        s_fault = wt.score_flog_trial(faulted, 0, 3500.0)
        self.assertTrue(s_clean["ok"])
        self.assertTrue(s_osc["ok"])
        self.assertFalse(s_fault["ok"])
        self.assertLess(s_clean["score"], s_osc["score"])

    def test_partial_config_h_update_and_profiles(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            cfg_h = tmp_path / "friction_config.h"
            cfg_h.write_text(SAMPLE_CONFIG_H, encoding="utf-8")

            updated = wt.update_friction_config_h(
                cfg_h,
                {1: {"kp": 1.95, "ki": 0.25, "current_limit": 12000.0}, 2: {"kp": 2.85, "ki": 0.35}},
            )
            self.assertAlmostEqual(updated[1]["kp"], 1.95)
            self.assertAlmostEqual(updated[1]["current_limit"], 12000.0)
            self.assertAlmostEqual(updated[2]["kp"], 2.85)
            # Untouched wheel 3 must remain exactly 4.00 / 0.60 / 14000.0
            self.assertAlmostEqual(updated[3]["kp"], 4.00)
            self.assertAlmostEqual(updated[3]["ki"], 0.60)
            self.assertAlmostEqual(updated[3]["current_limit"], 14000.0)
            reparsed = wt.parse_friction_config_h(cfg_h)
            self.assertEqual(reparsed, updated)

            prof_dir = tmp_path / "profiles"
            saved = wt.save_profile("set_ab", updated, notes="unit test", profiles_dir=prof_dir)
            self.assertTrue(saved.exists())
            loaded = wt.load_profile("set_ab", profiles_dir=prof_dir)
            self.assertAlmostEqual(loaded["wheels"]["1"]["kp"], 1.95)
            listed = wt.list_profiles(profiles_dir=prof_dir)
            self.assertEqual(len(listed), 1)

    def test_e2e_mocked_two_wheel_tune(self) -> None:
        clock = FakeClock()
        mock_tx = MockBoardTransport(clock, alphas=(6.0, 2.2, 4.0))
        client = wt.BoardClient(mock_tx)

        with mock.patch("wheel_tuner.time.monotonic", side_effect=clock.monotonic), \
             mock.patch("wheel_tuner.time.sleep", side_effect=clock.sleep):
            info = client.acquire_control(need_mask=0b011, max_temp=60)
            self.assertEqual(info["param"]["count"], 13)

            tuner = wt.WheelTuner(client, max_temp=60)
            results = {}
            for w in (1, 2):
                d = tuner.stage1_direction_check(w, 14000.0)
                self.assertGreater(d["end_rpm"], 300)
                model, kp0, ki0 = tuner.stage2_identify(w, 14000.0)
                res = tuner.stage3_tune_wheel(w, kp0, ki0, 14000.0, tune_rpm=3500, verify_rpm=5000, hold_s=2.4)
                results[w] = res

            # Wheel 2 is heavier (smaller alpha), so its baseline Kp0 should be larger than Wheel 1's.
            multi = tuner.stage4_multi_wheel_verify([1, 2], results)
            client.release_control()

        self.assertTrue(multi["3000"]["all_ready"])
        self.assertTrue(multi["5000"]["all_ready"])
        self.assertEqual(mock_tx.source, "REMOTE")
        self.assertGreater(results[2]["kp"], 0.5)
        self.assertIn("source remote", mock_tx.history)
        last_motor_cmd = "off"
        for cmd in mock_tx.history:
            if cmd == "off" or cmd.startswith("set "):
                last_motor_cmd = cmd
            elif cmd == "status detail":
                self.assertEqual(last_motor_cmd, "off", "status detail must not run while keepalive `set` is active")

    def test_e2e_reversed_and_stall_abort(self) -> None:
        clock = FakeClock()
        tx_rev = MockBoardTransport(clock, reverse_wheels={2})
        c_rev = wt.BoardClient(tx_rev)
        with mock.patch("wheel_tuner.time.monotonic", side_effect=clock.monotonic), \
             mock.patch("wheel_tuner.time.sleep", side_effect=clock.sleep):
            c_rev.acquire_control(need_mask=0b010)
            tuner = wt.WheelTuner(c_rev)
            with self.assertRaisesRegex(RuntimeError, "DIRECTION REVERSED"):
                tuner.stage1_direction_check(2, 14000.0)

        clock2 = FakeClock()
        tx_stall = MockBoardTransport(clock2, stall_wheels={1})
        c_stall = wt.BoardClient(tx_stall)
        with mock.patch("wheel_tuner.time.monotonic", side_effect=clock2.monotonic), \
             mock.patch("wheel_tuner.time.sleep", side_effect=clock2.sleep):
            c_stall.acquire_control(need_mask=0b001)
            tuner2 = wt.WheelTuner(c_stall)
            with self.assertRaisesRegex(RuntimeError, "Stall abort"):
                tuner2.stage1_direction_check(1, 14000.0)


if __name__ == "__main__":
    unittest.main()
