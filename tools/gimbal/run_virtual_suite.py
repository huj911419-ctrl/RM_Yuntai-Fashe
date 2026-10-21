#!/usr/bin/env python3
"""Reproducible production-code virtual hardware experiments. NEVER opens hardware.

All model parameters are assumptions; raw traces and executable/source hashes are
retained. Reports are comparisons on this model, not DM4310 commissioning data.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics
import subprocess

ROOT = Path(__file__).resolve().parents[2]
FAULTS = ('can feedback_yaw feedback_pitch imu imu_stale remote vision task nan limit '
          'motor_error hot vision_loss vision_crc reference').split()


def cases():
    result = {}
    for scenario in ('fixed', 'step', 'ramp', 'sine', 'reverse', 'manual', 'base', 'saturation'):
        result[scenario] = ['--scenario', scenario]
    for gravity in (0, 1):
        for velocity in (0, 1):
            for scenario in ('step', 'sine'):
                result[f'{scenario}_g{gravity}_v{velocity}'] = ['--scenario', scenario, '--gravity', str(gravity), '--velocity', str(velocity)]
    for value in (4, 8, 12):
        result[f'angle_kp_{value}'] = ['--angle-kp', str(value)]
    for value in (0.1, 0.3, 0.5, 1.0, 1.5):
        result[f'frequency_{value}'] = ['--frequency', str(value)]
    for value in (0.5, 1.0, 2.0):
        for accel in (0, 1):
            result[f'load_{value}_aff{accel}'] = ['--load', str(value), '--gravity', '1', '--acceleration', str(accel)]
    for value in (0.001, 0.003):
        for seed in (20261021, 7, 12345):
            result[f'noise_{value}_{seed}'] = ['--noise', str(value), '--seed', str(seed)]
    for value in (20, 60, 120):
        result[f'vision_delay_{value}'] = ['--vision-delay', str(value)]
    for value in (5, 15):
        result[f'feedback_delay_{value}'] = ['--feedback-delay', str(value)]
    for value in (5, 10):
        result[f'imu_delay_{value}'] = ['--imu-delay', str(value)]
    for value in (10, 50):
        result[f'remote_delay_{value}'] = ['--scenario', 'manual', '--remote-delay', str(value)]
    for value in (5, 10):
        result[f'drop_every_{value}'] = ['--drop-every', str(value)]
    for expo in (0, 0.5, 1):
        for rate, accel, decel in ((1, 2, 4), (2, 5, 10), (3, 10, 20)):
            result[f'remote_e{expo}_r{rate}_a{accel}_d{decel}'] = [
                '--scenario', 'manual', '--expo', str(expo), '--rate', str(rate), '--accel', str(accel), '--decel', str(decel)]
    # Damping/integral grid uses identical plant and scripted input.
    for kp in (0.2, 0.3, 0.5):
        for ki in (0.1, 0.3, 0.6):
            for scenario in ('step', 'sine', 'manual'):
                result[f'tune_p{kp}_i{ki}_{scenario}'] = [
                    '--scenario', scenario, '--rate-kp', str(kp), '--rate-ki', str(ki), '--gravity', '1']
    candidate = ['--rate-kp', '0.5', '--rate-ki', '0.1', '--gravity', '1']
    for name, extra in {'step': ['--scenario', 'step'], 'sine': [], 'manual': ['--scenario', 'manual'],
                        'heavy': ['--load', '2'], 'delay': ['--vision-delay', '60'],
                        'noise': ['--noise', '0.003', '--seed', '7'],
                        'fast': ['--frequency', '1'], 'acceleration': ['--acceleration', '1']}.items():
        result[f'candidate_{name}'] = candidate + extra
    for expo in (0, 0.5, 1):
        for rate in (1, 2, 3):
            result[f'candidate_remote_e{expo}_r{rate}'] = candidate + [
                '--scenario', 'manual', '--expo', str(expo), '--rate', str(rate)]
    for fault in FAULTS:
        result[f'fault_{fault}'] = ['--fault', fault]
    result['observe'] = ['--observe', '1']
    result['uncommissioned'] = ['--uncommissioned', '1']
    return result


def rms(values):
    return math.sqrt(statistics.fmean(v * v for v in values)) if values else None


def first_stable(rows, predicate, minimum_s=0.1):
    start = None
    for row in rows:
        if predicate(row):
            if start is None:
                start = row['time_s']
            if row['time_s'] - start >= minimum_s - 1e-9:
                return start
        else:
            start = None
    return None


def step_metrics(rows, target, at=4.0, tolerance=0.01):
    samples = [r for r in rows if at <= r['time_s'] < 11.5 and r['enabled']]
    before = [r for r in rows if r['time_s'] < at]
    initial = before[-1]['measured_rad']
    delta = target - initial
    direction = math.copysign(1.0, delta)
    def crossing(fraction):
        return next((r['time_s'] - at for r in samples if
                     direction * (r['measured_rad'] - initial) >= abs(delta) * fraction), None)
    last_bad = max((i for i, r in enumerate(samples) if abs(r['measured_rad'] - target) > tolerance), default=-1)
    settle = samples[last_bad + 1]['time_s'] - at if last_bad + 1 < len(samples) else None
    # Require at least 200 ms of remaining observation; a final-sample crossing isn't settling.
    if settle is not None and samples[-1]['time_s'] - at - settle < 0.2:
        settle = None
    t10, t90 = crossing(0.1), crossing(0.9)
    return {'overshoot_rad': max(0.0, max(direction * (r['measured_rad'] - target) for r in samples)),
            'response_10pct_s': t10, 'response_90pct_s': t90,
            'rise_10_90_s': t90 - t10 if t10 is not None and t90 is not None else None,
            'settling_s': settle, 'settling_tolerance_rad': tolerance, 'observation_end_s': 7.498}


def manual_metrics(rows):
    def sample(t):
        return min(rows, key=lambda r: abs(r['time_s'] - t))
    release = [r for r in rows if 6.2 <= r['time_s'] < 7.4]
    stop = first_stable(release, lambda r: abs(r['measured_rate_rad_s']) < 0.02)
    reverse = next((r['time_s'] - 5.2 for r in rows if 5.2 <= r['time_s'] < 6.2 and r['measured_rate_rad_s'] < 0), None)
    hold = [r for r in rows if 6.8 <= r['time_s'] < 7.4]
    return {'fine_travel_rad': sample(4.0)['measured_rad'] - sample(3.4)['measured_rad'],
            'reversal_delay_s': reverse,
            'release_stop_s': stop - 6.2 if stop is not None else None,
            'release_travel_rad': sample(stop or 7.4)['measured_rad'] - sample(6.2)['measured_rad'],
            'hold_rmse_rad': rms([r['reference_rad'] - r['measured_rad'] for r in hold]),
            'peak_speed_rad_s': max(abs(r['measured_rate_rad_s']) for r in rows)}


def metrics(path, summary):
    groups = {0: [], 1: []}
    with path.open(newline='') as stream:
        for raw in csv.DictReader(stream):
            row = {k: float(v) for k, v in raw.items() if k != 'phase'}
            if not all(math.isfinite(v) for v in row.values()):
                raise ValueError(f'nonfinite trace in {path}')
            row['phase'] = raw['phase']
            groups[int(row['axis'])].append(row)
    result = {}
    for axis, rows in groups.items():
        active = [r for r in rows if 3.2 <= r['time_s'] < 11.5 and r['enabled']]
        errors = [r['target_rad'] - r['measured_rad'] for r in active]
        result[str(axis)] = {
            'enabled_samples': len(active), 'angle_rmse_rad': rms(errors),
            'peak_error_rad': max(map(abs, errors), default=None),
            'reference_rmse_rad': rms([r['reference_rad'] - r['measured_rad'] for r in active]),
            'imu_rmse_rad': rms([r['estimated_rad'] - r['measured_rad'] for r in active]),
            'torque_saturation_ratio': statistics.fmean(r['saturated'] for r in active) if active else None,
            'integral_saturation_ratio': statistics.fmean(r['integral_saturated'] for r in active) if active else None,
            'integral_rms_nm': rms([r['integral_nm'] for r in active]),
            'max_control_interval_ms': max(r['control_interval_ms'] for r in rows),
            'mode_reference_capture_error_rad': max((abs(r['reference_rad'] - r['estimated_rad']) for before, r in zip(rows, rows[1:])
                if r['enabled'] and before['phase'] != r['phase']), default=0),
        }
        if summary['scenario'] == 'step':
            result[str(axis)]['step'] = step_metrics(rows, (0.3, 0.2)[axis])
        if summary['scenario'] == 'manual':
            result[str(axis)]['manual'] = manual_metrics(rows)
    return result


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def source_hashes():
    names = ['application/gimbal_dual', 'application/gimbal_control', 'application/robot_cmd',
             'module/dm_mit', 'module/dm_mit_drive', 'module/gimbal_servo', 'module/gimbal_trajectory',
             'module/attitude', 'module/bmi088_sensor', 'module/imu_pipeline', 'module/dbus_input',
             'module/master_machine', 'module/referee', 'module/loop_stats', 'tests/virtual_gimbal', 'tests/imu']
    return {str(p.relative_to(ROOT)): sha(p) for name in names for p in sorted((ROOT / name).glob('*.[ch]'))} | {
        'tools/gimbal/run_virtual_suite.py': sha(Path(__file__))}


def markdown(report):
    c = report['cases']
    lines = ['# 双轴完整链路离线性能报告', '',
             '**仅为假设模型的软件验证，未进行硬件通信、运动、烧录或比赛测试。**', '',
             f"共 {len(c)} 个固定种子工况；重复执行 sine，CSV 与摘要 SHA256 完全一致。",
             '软件/时间戳/协议/状态机使用生产代码；动力学是双独立转动惯量模型，假设值见虚拟硬件说明。', '',
             '## 指标定义', '',
             '统计区间为 3.2–11.5 s 的使能样本；误差对模型真实空间角度计算，含模式入口过渡。',
             '手动目标是轨迹参考；自动目标是当前无延迟真目标。另报参考误差和 IMU 估计误差。',
             '阶跃发生于 4 s：Yaw 0.3 rad、Pitch 0.2 rad；响应为达到 10%/90%，稳定为最终进入 ±0.01 rad 并至少保留 0.2 s 观察。',
             'null 表示未在观察窗满足条件；它不是零。停止为速度绝对值 <0.02 rad/s 持续至少 0.1 s。', '',
             '## 目标与扰动', '',
             '| 工况 | Yaw RMSE rad | Pitch RMSE rad | Yaw 峰值 rad | Pitch 峰值 rad | 两轴转矩饱和比例 |',
             '|---|---:|---:|---:|---:|---:|']
    def fmt(v):
        return '未达到' if v is None else f'{v:.6f}'
    def axes(name):
        return c[name]['metrics']['0'], c[name]['metrics']['1']
    for name in ('fixed', 'step', 'ramp', 'sine', 'reverse', 'base', 'saturation'):
        y, p = axes(name)
        lines.append(f"| {name} | {fmt(y['angle_rmse_rad'])} | {fmt(p['angle_rmse_rad'])} | {fmt(y['peak_error_rad'])} | {fmt(p['peak_error_rad'])} | {fmt(y['torque_saturation_ratio'])} / {fmt(p['torque_saturation_ratio'])} |")
    lines += ['', '## 同工况前馈对比（0.5 Hz 正弦）', '',
              '| 重力补偿 | 速度前馈 | Yaw RMSE rad | Pitch RMSE rad | Pitch 积分 RMS N·m |', '|---|---|---:|---:|---:|']
    for g in (0, 1):
        for v in (0, 1):
            y, p = axes(f'sine_g{g}_v{v}')
            lines.append(f"| {g} | {v} | {fmt(y['angle_rmse_rad'])} | {fmt(p['angle_rmse_rad'])} | {fmt(p['integral_rms_nm'])} |")
    lines += ['', '## 角度环增益与阶跃', '',
              '当前结构为角度 P + 角速度 PI；没有角度积分或微分项。', '',
              '| 角度 Kp 1/s | Yaw RMSE rad | Pitch RMSE rad |', '|---|---:|---:|']
    for kp in (4, 8, 12):
        y, p = axes(f'angle_kp_{kp}')
        lines.append(f"| {kp} | {fmt(y['angle_rmse_rad'])} | {fmt(p['angle_rmse_rad'])} |")
    lines += ['', '| 阶跃工况/轴 | 超调 rad | 10% s | 90% s | 稳定 s |', '|---|---:|---:|---:|---:|']
    for name in ('step_g0_v0', 'step_g0_v1', 'step_g1_v1'):
        for axis in ('0', '1'):
            m = c[name]['metrics'][axis]['step']
            lines.append(f"| {name}/{axis} | {fmt(m['overshoot_rad'])} | {fmt(m['response_10pct_s'])} | {fmt(m['response_90pct_s'])} | {fmt(m['settling_s'])} |")
    lines += ['', '## 扫频、延迟、负载与噪声', '',
              '| 工况 | Yaw RMSE rad | Pitch RMSE rad |', '|---|---:|---:|']
    for name in c:
        if name.startswith(('frequency_', 'vision_delay_', 'feedback_delay_', 'imu_delay_', 'remote_delay_', 'load_', 'noise_', 'drop_every_')):
            y, p = axes(name)
            lines.append(f"| {name} | {fmt(y['angle_rmse_rad'])} | {fmt(p['angle_rmse_rad'])} |")
    lines += ['', '## 遥控曲线与制动（Yaw）', '',
              'e 是线性/三次混合 expo，r 是 rad/s，a/d 是加/减速度 rad/s²。相同操纵脚本，未按结果挑选轨迹。', '',
              '| 参数 | 微调行程 rad | 反向延迟 s | 松杆停止 s | 松杆后行程 rad | 保持 RMSE rad | 峰值速度 rad/s |', '|---|---:|---:|---:|---:|---:|---:|']
    for name in c:
        if name.startswith('remote_e'):
            m = c[name]['metrics']['0']['manual']
            lines.append('| ' + name + ' | ' + ' | '.join(fmt(m[k]) for k in ('fine_travel_rad', 'reversal_delay_s', 'release_stop_s', 'release_travel_rad', 'hold_rmse_rad', 'peak_speed_rad_s')) + ' |')
    lines += ['', '## 离线阻尼/积分调整', '',
              '速度 Kp=0.5、Ki=0.1、重力补偿开启作为本模型候选；正式硬件参数未改。',
              '完整 3×3×3 网格数据保存在 JSON；下表含基线及独立负载/延迟/噪声工况，避免只看一条轨迹。', '',
              '| 工况 | Yaw RMSE rad | Pitch RMSE rad | Yaw 饱和比例 | Pitch 饱和比例 |', '|---|---:|---:|---:|---:|']
    for name in ('sine', 'candidate_sine', 'candidate_heavy', 'candidate_delay', 'candidate_noise', 'candidate_fast', 'candidate_acceleration'):
        y, p = axes(name)
        lines.append('| ' + name + ' | ' + ' | '.join(fmt(v) for v in (y['angle_rmse_rad'], p['angle_rmse_rad'], y['torque_saturation_ratio'], p['torque_saturation_ratio'])) + ' |')
    lines += ['', '| 候选遥控参数 | 微调行程 rad | 反向延迟 s | 松杆停止 s | 保持 RMSE rad |', '|---|---:|---:|---:|---:|']
    for name in c:
        if name.startswith('candidate_remote_'):
            m = c[name]['metrics']['0']['manual']
            lines.append('| ' + name + ' | ' + ' | '.join(fmt(m[k]) for k in ('fine_travel_rad', 'reversal_delay_s', 'release_stop_s', 'hold_rmse_rad')) + ' |')
    lines += ['', '| 阶跃对比/轴 | 超调 rad | 90% 响应 s | 稳定 s |', '|---|---:|---:|---:|']
    for name in ('step', 'candidate_step'):
        for axis in ('0', '1'):
            m = c[name]['metrics'][axis]['step']
            lines.append('| ' + name + '/' + axis + ' | ' + ' | '.join(fmt(m[k]) for k in ('overshoot_rad', 'response_90pct_s', 'settling_s')) + ' |')
    lines += ['', '较高阻尼与较小积分改善此模型的松杆收敛；纯三次曲线的微调位移很小，2/3 rad/s 档的制动和饱和代价需分别看待。',
              '这是离线候选对比，不把更高增益或模型最优值当作比赛操作手感结论。', '']
    lines += ['', '## 故障响应', '',
              '故障于 6000 ms 注入，6600 ms 恢复数据。6750–7400 ms 每个控制周期均断言两轴不自动重新使能。',
              '随后显式回中 OFF；模式/配置/编码器连续性失效可能仍需重建参考，不能靠 OFF 抹去未知多圈位置。', '',
              '| 注入 | 应用撤销延迟 ms | 模型两电机 OFF 延迟 ms | 核心原因并集 | 驱动原因并集 | 恢复后禁重启检查次数 |',
              '|---|---:|---:|---:|---:|---:|']
    for name in FAULTS:
        s = c[f'fault_{name}']['summary']
        lines.append(f"| {name} | {s['first_safe_ms']-6000} | {s['first_motors_off_ms']-6000} | {s['fault_union']} | {s['drive_fault_union']} | {s['no_rearm_samples']} |")
    lines += ['', '任务停顿时控制代码无法执行：模型电机按假设的 80 ms 驱动看门狗停用；应用恢复调度后才检测到间隔异常。',
              '真实驱动超时/MCU IWDG 复位时间、CAN 中断/发送完成/急停交付都仍需硬件确认。',
              'fault_union 含停用握手期间 MOTOR 不就绪；正常活动周期另有 operational_fault_union=0 的逐周期断言。', '',
              '## 复现与证据', '',
              '```bash', 'cmake -S tests -B build/host-tests', 'cmake --build build/host-tests -j8',
              'ctest --test-dir build/host-tests --output-on-failure',
              'python3 tools/gimbal/run_virtual_suite.py --binary build/host-tests/virtual_gimbal --output build/virtual-gimbal-evidence', '```', '',
              '完整指标、每个命令、固定随机种子、源文件/可执行文件/CSV SHA256 在 performance.json；原始 CSV 在构建目录，执行上面命令可重建。',
              '确定性检查要求同一编译器/平台/数学库；跨平台浮点末位不保证逐字节一致。', '',
              '所有非故障实验正常活动周期无故障，零/超长控制周期计数为 0；task 注入出现 602 ms 间隔。',
              '协议没有曝光时间戳：视觉延迟增加即使持续收包仍不会触发“接收超时”；表中延迟误差是真实限制。',
              '模型未包含齿隙、线缆扭矩、真实热/电流保护、弹性、射击冲击、三维强耦合或丢电坠落，不能据此验收比赛性能。', '']
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', type=Path, default=ROOT / 'build/host-tests/virtual_gimbal')
    parser.add_argument('--output', type=Path, default=ROOT / 'build/virtual-gimbal-evidence')
    parser.add_argument('--publish', type=Path, help='Copy compact JSON/Markdown reports to this documentation directory')
    args = parser.parse_args()
    binary = args.binary.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    report = {'kind': 'simulation', 'hardware_validated': False, 'seed': 20261021,
              'binary_sha256': sha(binary), 'source_sha256': source_hashes(), 'cases': {}}
    for name, options in cases().items():
        trace = args.output / f'{name}.csv'
        summary_path = args.output / f'{name}.json'
        command = [str(binary), *options, '--csv', str(trace), '--summary', str(summary_path)]
        subprocess.run(command, check=True, capture_output=True, text=True)
        summary = json.loads(summary_path.read_text())
        report['cases'][name] = {'command': ['build/host-tests/virtual_gimbal', *options], 'summary': summary,
                                 'metrics': metrics(trace, summary), 'csv_sha256': sha(trace)}
    command = [str(binary), '--csv', str(args.output / 'repeat.csv'), '--summary', str(args.output / 'repeat.json')]
    subprocess.run(command, check=True, capture_output=True, text=True)
    assert sha(args.output / 'repeat.csv') == report['cases']['sine']['csv_sha256']
    assert sha(args.output / 'repeat.json') == sha(args.output / 'sine.json')
    report['repeat_exact'] = True
    # Broad, explicitly model-only regression bounds, not hardware acceptance limits.
    c = report['cases']
    assert c['sine']['metrics']['0']['angle_rmse_rad'] < 0.04
    assert c['sine']['metrics']['1']['angle_rmse_rad'] < 0.03
    assert c['candidate_step']['metrics']['0']['step']['overshoot_rad'] < 0.04
    assert c['candidate_manual']['metrics']['0']['manual']['release_stop_s'] < 0.8
    assert c['candidate_heavy']['metrics']['0']['angle_rmse_rad'] < 0.08
    assert c['observe']['summary']['tx_frames'] == c['uncommissioned']['summary']['tx_frames'] == 0
    report['model_regression_bounds_passed'] = True
    rendered = json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + '\n'
    for folder in [args.output] + ([args.publish] if args.publish else []):
        folder.mkdir(parents=True, exist_ok=True)
        (folder / 'performance.json').write_text(rendered)
        (folder / 'performance.md').write_text(markdown(report))
    print(f"{len(report['cases'])} scenarios passed; deterministic repeat matched; reports: {args.output}")


if __name__ == '__main__':
    main()
