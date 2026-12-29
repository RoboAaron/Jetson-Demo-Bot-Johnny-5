"""Tests for tuning_code/run_report.py using small made-up logs."""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tuning_code'))

import pytest
import run_report as rr
from fast_recording import COLUMNS


def stamp(t):
    return f'[{int(t // 3600) % 24:02d}:{int(t // 60) % 60:02d}:{t % 60:06.3f}]'


def r_line(t, arm=1, roll=0.8, vel=0.0, yaw=0.0, gyro=0.0, yaw_on='OFF'):
    return (f'{stamp(t)} R:{roll:.2f},P:0.00,Y:{yaw:.2f},AI:{roll:.2f},Err:{roll - 0.8:.2f},YawErr:0.00,'
            f'Vel:{vel:.3f},RawVel:{vel:.3f},VelSet:0.000,VelPID:0.000,RollOut:0.10,YawOut:0.00,Left:0.10,'
            f'Right:0.10,Setpt:0.80,Mode:PID,Yaw:{yaw_on},Log:OFF,GyroRate:{gyro:.4f},Seq:1,Ms:1,LoopUs:1,'
            f'MaxLoopUs:1,Arm:{arm}')


def write_log(tmp_path, lines, name='robot_log_20261228_120000.txt'):
    path = tmp_path / name
    path.write_text('# header\n' + '\n'.join(lines) + '\n', encoding='utf-8')
    return path


def drive(t0, seconds, **kw):
    """20 Hz rows; callables are given seconds since t0."""
    return [r_line(t0 + i * 0.05, **{k: v(i * 0.05) if callable(v) else v for k, v in kw.items()})
            for i in range(int(seconds * 20))]


def test_still_roll_and_turn_are_measured(tmp_path):
    lines = [r_line(99.9, arm=0)]
    lines += drive(100, 11, gyro=lambda t: math.radians(2.0) * (1 if round(t * 20) % 2 else -1))
    lines += drive(111, 2, vel=0.5, yaw=lambda t: ((170 + 10 * t) + 180) % 360 - 180)  # crosses +/-180
    lines += [r_line(113, arm=0)]
    runs, saw_arm = rr.load_runs(write_log(tmp_path, lines))
    assert saw_arm and len(runs) == 1 and runs[0]['ended'] == 'disarmed'
    a = rr.analyze(runs[0])
    assert a['still_s'] == pytest.approx(9.95, abs=0.1)      # first second skipped
    assert a['still_shake'] == pytest.approx(2.0, abs=0.01)
    assert len(a['rolls']) == 1 and a['rolls'][0]['dist'] == pytest.approx(1.0, abs=0.05)
    assert a['turn_net'] == pytest.approx(189.5, abs=0.5)    # 0 to 170, then 19.5 more


def test_reversing_makes_two_rolls_and_short_dips_do_not(tmp_path):
    lines = drive(100, 2, vel=0.3) + drive(102, 0.3, vel=0.01) + drive(102.3, 1, vel=0.3) + drive(103.3, 2, vel=-0.3)
    rolls = rr.analyze(rr.load_runs(write_log(tmp_path, lines))[0][0])['rolls']
    assert [math.copysign(1, r['dist']) for r in rolls] == [1, -1]


def test_settings_change_trip_and_new_errors_are_flagged(tmp_path):
    def gains(kp):
        return f'GAINS:Kp={kp},Ki=0.00,Kd=0.060,Dsrc=gyro,Setpt:0.80,MaxI=3.0,Filt=0.25,VelLoop=1,Dither=0.08@40Hz'

    def bus(bad):
        return f'I2C:khz=400,rv=200,gyro=100,readUs=800,maxReadUs=900,busy=25,step=0.1,empty=5,bad={bad},resets=0,timeouts=0'
    lines = [f'{stamp(99)} {gains("1.50")}', f'{stamp(99)} {bus(2)}']
    lines += drive(100, 3) + [f'{stamp(103)} {gains("1.80")}', f'{stamp(103)} {bus(3)}'] + drive(103, 1)
    lines += [f'{stamp(104)} ⚠️  OVERSPEED: LEFT wheel 2.40 m/s (limit 2.0) — BOTH motors latched OFF',
              r_line(104.05, arm=0)]
    run = rr.load_runs(write_log(tmp_path, lines))[0][0]
    a = rr.analyze(run)
    assert run['settings']['Kp'] == '1.50' and run['changed'] == {'Kp': ['1.50', '1.80']}
    assert 'OVERSPEED' in run['trip'] and a['imu_faults'] == 1
    text = ' '.join(rr.warnings_for(run, a))
    assert 'settings changed' in text and 'safety trip' in text and '1 new IMU bus errors' in text


def test_wheel_ratio_ignores_turning_and_needs_enough_readings(tmp_path):
    def diag(t, left, right):
        return f'{stamp(t)} VESC_DIAG: L[bAge=1 rx=1 ok=1 crc=0 len=0 rst=0] | R[bAge=1 rx=1 ok=1 crc=0 len=0 rst=0] vL={left} vR={right}'
    base = drive(100, 2)
    good = [diag(101, 0.42, 0.30), diag(101.1, -0.28, -0.20), diag(101.2, 0.14, 0.10), diag(101.3, 0.5, -0.1)]
    assert rr.analyze(rr.load_runs(write_log(tmp_path, base + good))[0][0])['wheel_ratio'] == pytest.approx(1.4)
    assert rr.analyze(rr.load_runs(write_log(tmp_path, base + good[:2]))[0][0])['wheel_ratio'] is None


def test_runs_across_midnight_and_log_left_armed(tmp_path):
    runs, _ = rr.load_runs(write_log(tmp_path, drive(86398, 4)))
    assert len(runs) == 1 and runs[0]['rows'][-1]['t'] - runs[0]['rows'][0]['t'] == pytest.approx(3.95, abs=0.01)
    assert 'still armed' in runs[0]['ended']


def test_command_line_handles_old_empty_and_multiple_logs(tmp_path, capsys):
    write_log(tmp_path, ['[12:00:00.000] R:1.00,P:0.00,Y:0.00,Err:0.10'], 'robot_log_20260101_000000.txt')
    write_log(tmp_path, drive(100, 3) + [r_line(103, arm=0)] + drive(110, 3), 'robot_log_20261228_130000.txt')
    rr.main(['--log-dir', str(tmp_path), '--last', '2'])
    out = capsys.readouterr().out
    assert 'No armed/disarmed status' in out and 'Comparison' in out and 'Run 2' in out
    with pytest.raises(SystemExit):
        rr.main(['--log-dir', str(tmp_path), 'nope'])


def test_fast_recording_finds_shake_frequency(tmp_path, capsys):
    rows = []
    for i in range(3000):
        r = dict.fromkeys(COLUMNS, 0)
        r.update(t_s=i * 0.002, gyro_dps=3 * math.sin(2 * math.pi * 20 * i * 0.002), armed=1,
                 rv_seq=(i * 2 // 5) % 256, gyro_seq=(i // 5) % 256)
        rows.append(','.join(str(r[c]) for c in COLUMNS))
    path = tmp_path / 'fast_20261228_120000.csv'
    path.write_text('# ver=1,Kp=1.50\n' + ','.join(COLUMNS) + '\n' + '\n'.join(rows) + '\n')
    rr.main([str(path)])
    out = capsys.readouterr().out
    assert 'strongest near 20.0 Hz' in out and 'shake 2.12' in out
    assert 'IMU 200/s, gyro 100/s' in out
