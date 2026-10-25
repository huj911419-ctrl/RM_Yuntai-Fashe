#!/usr/bin/env python3
"""Compile firmware profiles and inspect ARM call sites. NEVER flashes or probes."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gcc-path', type=Path)
    parser.add_argument('--jobs', type=int, default=8)
    parser.add_argument('--output', type=Path, default=ROOT / 'build/firmware-evidence')
    parser.add_argument('--publish', type=Path)
    args = parser.parse_args()
    compiler = str(args.gcc_path / 'arm-none-eabi-gcc') if args.gcc_path else shutil.which('arm-none-eabi-gcc')
    if not compiler:
        parser.error('ARM compiler missing: supply --gcc-path (no programmer required)')
    tool_dir = Path(compiler).parent
    args.output.mkdir(parents=True, exist_ok=True)
    configs = [(name, name, '') for name in ('gimbal_observe', 'gimbal_controlled', 'friction_bench')]
    configs += [
        ('observe_all_off', 'gimbal_observe', '-DBENCH_ENABLE_YAW=0 -DBENCH_ENABLE_PITCH=0 -DBENCH_ENABLE_REMOTE=0 -DBENCH_ENABLE_VISION=0 -DBENCH_ENABLE_IMU=0 -DBENCH_ENABLE_USB=0'),
        ('observe_remote_only', 'gimbal_observe', '-DBENCH_ENABLE_YAW=0 -DBENCH_ENABLE_PITCH=0 -DBENCH_ENABLE_IMU=0 -DBENCH_ENABLE_VISION=0'),
        ('observe_raw_imu', 'gimbal_observe', '-DBENCH_ENABLE_ATTITUDE=0'),
        ('observe_vision_off', 'gimbal_observe', '-DBENCH_ENABLE_VISION=0'),
        ('controlled_pitch_off', 'gimbal_controlled', '-DBENCH_ENABLE_PITCH=0'),
        ('friction_usb_off', 'friction_bench', '-DBENCH_ENABLE_USB=0'),
    ]
    report = {'hardware_validated': False, 'flash_executed': False,
              'compiler': subprocess.check_output([compiler, '--version'], text=True).splitlines()[0], 'builds': {}}
    for name, robot, defines in configs:
        build = Path('build') / (robot if name == robot else 'isolated' + '/' + name)
        command = ['make', f'ROBOT={robot}', f'BUILD_DIR={build}', f'GCC_PATH={tool_dir}', f'-j{args.jobs}']
        if defines:
            command += [f'BENCH_DEFINES={defines}']
        log = args.output / f'{name}.log'
        with log.open('w') as stream:
            subprocess.run(command, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT, check=True)
        stem = build / f'Meta-Embedded-NG-{robot}'
        elf = ROOT / stem.with_suffix('.elf')
        symbols = subprocess.check_output([str(tool_dir / 'arm-none-eabi-nm'), str(elf)], text=True)
        assert not re.search(r'\b(?:BenchTrialInit|BenchTrialStep|FireBudgetInit|FireBudgetUpdate|FireBudgetReserve|FeederControlInit|FeederControlStep|FirePermissionInit|FirePermissionStep|VirtualFeederTick|ShotSpeedInit|ShotSpeedEdge|ShotTrackerInit|ShotTrackerReserve)\b', symbols), f'offline-only feeder/permission/measurement code linked into {name}'
        disassembly = subprocess.check_output([str(tool_dir / 'arm-none-eabi-objdump'), '-d', str(elf)], text=True)
        if robot == 'friction_bench':
            if name == 'friction_usb_off':
                assert not re.search(r'\bFrictionRecorderPush\b', symbols)
            else:
                assert re.search(r'\bFrictionRecorderPush\b', symbols)
                assert re.search(r'\bFrictionRecordCommand\b', symbols)
        if robot.startswith('gimbal_'):
            def body(symbol):
                match = re.search(r'<'+symbol+r'>:\n(.*?)(?=\n\n|\Z)', disassembly, flags=re.S)
                assert match, f'missing linked symbol {symbol} in {name}'
                return match[1]
            assert '<DualRuntimeStep>' in body('GimbalTask')
            assert '<DualGimbalStep>' in body('DualRuntimeStep')
            assert '<GimbalTask>' in body('ControlTask')
            assert not re.search(r'\b(?:YawRateStep|DmVelocityStep|VirtualTick|VirtualRuntimeConfig)\b', symbols)
            if robot == 'gimbal_observe':
                assert '<HAL_FDCAN_AddMessageToTxFifoQ>' not in body('DualPortSendBatch')
                assert not re.search(r'\bHAL_FDCAN_AddMessageToTxFifoQ\b', symbols)
            if name == 'observe_all_off':
                assert not re.search(r'\b(?:MX_USB_DEVICE_Init|GimbalImuTask|ControlRecorderPush)\b', symbols)
        artifacts = {}
        for suffix in ('.elf', '.hex', '.bin'):
            path = ROOT / stem.with_suffix(suffix)
            artifacts[str(path.relative_to(ROOT))] = {'bytes': path.stat().st_size, 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}
        size = subprocess.check_output([str(tool_dir / 'arm-none-eabi-size'), str(elf)], text=True).splitlines()[-1].split()
        warnings = [line for line in log.read_text().splitlines() if 'warning:' in line]
        report['builds'][name] = {'command': command, 'text': int(size[0]), 'data': int(size[1]), 'bss': int(size[2]),
                                 'warnings_this_build': warnings, 'artifacts': artifacts, 'call_chain_checked': robot in ('gimbal_observe', 'gimbal_controlled')}
        print(f'{name}: OK, text/data/bss={size[0]}/{size[1]}/{size[2]}', flush=True)
    encoded = json.dumps(report, indent=2, ensure_ascii=False) + '\n'
    (args.output / 'firmware.json').write_text(encoded)
    if args.publish:
        args.publish.mkdir(parents=True, exist_ok=True)
        (args.publish / 'firmware.json').write_text(encoded)


if __name__ == '__main__':
    main()
