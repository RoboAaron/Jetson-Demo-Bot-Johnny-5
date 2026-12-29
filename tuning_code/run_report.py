#!/usr/bin/env python3
"""
Summarize balance runs from robot_log_*.txt and 500 Hz fast_*.csv files.

    python3 tuning_code/run_report.py                 newest robot log
    python3 tuning_code/run_report.py 172944 173023   these logs, plus a comparison
    python3 tuning_code/run_report.py --last 3        the newest three logs

Each stretch with the motors armed is reported as one run. The log cannot show pushes,
catches, or whether the wheels were raised, so note those yourself.
"""

import argparse
import csv
import math
import re
import sys
from pathlib import Path

LOG_DIR = Path(__file__).resolve().parent / 'logs'
STAMP = re.compile(r'\[(\d\d):(\d\d):(\d\d\.\d+)\] (.*)')
STILL_MPS = 0.02          # firmware's velocity deadband
STILL_WINDOW_S = 1.0      # a still stretch must last at least this long
ARM_SETTLE_S = 1.0        # skip the 0.75 s current ramp after arming
ROLL_MPS = 0.05           # faster than this counts as rolling
RAISED_MPS = 1.5          # speeds the robot should not reach on the floor yet
MERGE_GAP_S = 0.5         # brief slowdowns do not split a roll in two
SETTING_KEYS = ('Kp', 'Ki', 'Kd', 'Setpt', 'MaxI', 'Filt', 'VelLoop', 'Notch', 'Shake', 'hold', 'Dither',
                'velKp', 'velKi', 'yawKp', 'match', 'khz', 'Yaw')


def rms(values):
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else None


def spread(values):
    if not values:
        return None
    mean = sum(values) / len(values)
    return rms([v - mean for v in values])


def median(values):
    s = sorted(values)
    n = len(s)
    return None if not n else (s[n // 2] if n % 2 else (s[n // 2 - 1] + s[n // 2]) / 2)


def wrap_deg(d):
    return (d + 180.0) % 360.0 - 180.0


def key_values(text):
    """Parse 'A=1,B:2'. Older firmware mixes both separators in one line."""
    out = {}
    for part in text.split(','):
        m = re.match(r'\s*(\w+)[=:](.*)', part)
        if m:
            out[m[1]] = m[2].strip()
    return out


def number(value, default=None):
    try:
        f = float(value)
        return f if math.isfinite(f) else default
    except (TypeError, ValueError):
        return default


# --- Robot log ------------------------------------------------------------------

def load_runs(path):
    """Return (runs, saw_arm_field). A run is one armed stretch."""
    runs, run, saw_arm = [], None, False
    settings, bus, link = {}, None, None
    day, last_clock = 0.0, None
    prev_t = None

    def finish(reason):
        nonlocal run
        if run and run['rows']:
            run['ended'] = reason
            runs.append(run)
        run = None

    with open(path, encoding='utf-8', errors='replace') as f:
        for line in f:
            m = STAMP.match(line)
            if not m:
                continue
            clock = int(m[1]) * 3600 + int(m[2]) * 60 + float(m[3])
            if last_clock is not None and clock < last_clock - 43200:
                day += 86400.0
            last_clock = clock
            t, body = clock + day, m[4]

            if body.startswith('R:'):
                d = key_values(body)
                if 'Arm' not in d:
                    continue
                saw_arm = True
                values = [number(d.get(k)) for k in ('R', 'Err', 'Y', 'Vel', 'RollOut', 'GyroRate')]
                if None in values:
                    continue
                row = dict(zip(('roll', 'err', 'yaw', 'vel', 'out', 'gyro'), values), t=t)
                row['gyro'] = math.degrees(row['gyro'])
                settings['Yaw'] = d.get('Yaw', '?')
                if d['Arm'].strip() == '1':
                    if run is None:
                        run = {'file': Path(path).name, 'start': m.group(1, 2, 3), 'rows': [], 'events': [],
                               'settings': dict(settings), 'changed': {}, 'wheels': [], 'bus': [],
                               'poll': [], 'bus0': bus, 'link0': link, 'link1': link}
                    run['rows'].append(row)
                    note_settings(run, settings)
                elif run is not None:
                    finish('disarmed')
                    prev_t = t
            elif body.startswith('GAINS:'):
                settings.update({k: v for k, v in key_values(body[6:]).items() if k in SETTING_KEYS})
            elif body.startswith('I2C:'):
                bus = key_values(body[4:])
                settings['khz'] = bus.get('khz', '?')
                if run:
                    run['bus'].append(bus)
            elif body.startswith('WHEELS:'):
                w = key_values(body[7:])
                settings.update({k: v for k, v in w.items() if k in SETTING_KEYS})
                if run:
                    run['poll'].append((number(w.get('hzL')), number(w.get('hzR')), number(w.get('trim'))))
            elif body.startswith('VESC_DIAG:'):
                errors = sum(int(x) for x in re.findall(r'(?:crc|len)=(\d+)', body))
                link = errors
                v = re.search(r'vL=([-\d.]+) vR=([-\d.]+)', body)
                if run:
                    run['link1'] = errors
                    if v:
                        run['wheels'].append((float(v[1]), float(v[2])))
            elif body.startswith('SYNC:'):
                d = key_values(body[5:])
                for src, dst in (('Kp_vel', 'velKp'), ('Ki_vel', 'velKi'), ('Kp_yaw', 'yawKp')):
                    if number(d.get(src)) is not None:
                        settings[dst] = f'{float(d[src]):.2f}'
            elif '⚠️' in body and 'SAFETY: Roll' not in body:
                text = body.replace('⚠️', '').strip()
                if run:
                    run['events'].append((t, text))
                    if 'latched OFF' in text or 'LOST' in text or 'STALE' in text:
                        run['trip'] = text
                elif runs and prev_t is not None and t - prev_t < 0.5 and 'latched OFF' in text:
                    runs[-1].setdefault('trip', text)
    finish('log ended while still armed')
    return runs, saw_arm


def note_settings(run, settings):
    for key, value in settings.items():
        first = run['settings'].setdefault(key, value)
        if value != first:
            run['changed'].setdefault(key, [first])
            if run['changed'][key][-1] != value:
                run['changed'][key].append(value)


def longest_still(rows):
    """Longest stretch with the wheels stopped, after the arming ramp.

    Short stretches between rolls are still settling, so mixing them in would make a
    calm robot look shaky.
    """
    best, current = [], []
    for r in rows + [None]:
        if (r is not None and r['t'] - rows[0]['t'] >= ARM_SETTLE_S
                and abs(r['vel']) < STILL_MPS and abs(r['err']) < 1.5):
            current.append(r)
            continue
        if len(current) > len(best):
            best = current
        current = []
    if best and best[-1]['t'] - best[0]['t'] >= STILL_WINDOW_S:
        return best
    return []


def roll_episodes(rows):
    """Continuous rolls in one direction as (start time, signed metres, top speed)."""
    episodes, cur, last_fast = [], None, None
    for a, b in zip(rows, rows[1:]):
        dt = b['t'] - a['t']
        v = a['vel']
        sign = 1 if v > 0 else -1
        fast = abs(v) >= ROLL_MPS
        if cur and ((fast and sign != cur['sign']) or a['t'] - last_fast > MERGE_GAP_S):
            episodes.append(cur)
            cur = None
        if fast:
            if cur is None:
                cur = {'t': a['t'], 'sign': sign, 'dist': 0.0, 'top': 0.0}
            last_fast = a['t']
            cur['top'] = max(cur['top'], abs(v))
        if cur and dt < 0.5:
            cur['dist'] += v * dt
    if cur:
        episodes.append(cur)
    return [e for e in episodes if abs(e['dist']) >= 0.05]


def analyze(run):
    rows = run['rows']
    still = longest_still(rows)
    heading = [0.0]
    for a, b in zip(rows, rows[1:]):
        heading.append(heading[-1] + wrap_deg(b['yaw'] - a['yaw']))
    # Compare wheels only when both clearly roll the same way
    pairs = [(l, r) for l, r in run['wheels'] if l * r > 0 and min(abs(l), abs(r)) >= 0.05]
    bus, bus0 = run['bus'], run['bus0'] or (run['bus'][0] if run['bus'] else None)
    faults = None
    if bus:
        faults = 0
        for key in ('empty', 'bad', 'resets', 'timeouts'):
            faults += max(0.0, number(bus[-1].get(key), 0.0) - number(bus0.get(key), 0.0))
    link = None
    if run['link0'] is not None and run['link1'] is not None:
        link = max(0, run['link1'] - run['link0'])
    dt = [b['t'] - a['t'] for a, b in zip(rows, rows[1:])]
    return {
        'seconds': rows[-1]['t'] - rows[0]['t'],
        'still_s': still[-1]['t'] - still[0]['t'] if still else 0.0,
        'still_shake': rms([r['gyro'] for r in still]),
        'still_angle': spread([r['err'] for r in still]),
        'still_out': rms([r['out'] for r in still]),
        'top': max(abs(r['vel']) for r in rows),
        'rolls': roll_episodes(rows),
        'turn_net': heading[-1],
        'turn_range': max(heading) - min(heading),
        'wheel_ratio': median([l / r for l, r in pairs]) if len(pairs) >= 3 else None,
        'wheel_pairs': len(pairs),
        'peak_err': max(abs(r['err']) for r in rows),
        'peak_out': max(abs(r['out']) for r in rows),
        'imu_min': min((number(b.get('rv'), 0.0) for b in bus), default=None),
        'gyro_min': min((number(b.get('gyro'), 0.0) for b in bus), default=None),
        'imu_faults': faults,
        'link_errors': link,
        'poll': [median([p[i] for p in run['poll'] if p[i] is not None]) for i in range(3)] if run['poll'] else None,
        'gap': max(dt, default=0.0),
    }


def fmt(value, spec, unit='', missing='n/a'):
    return missing if value is None else f'{value:{spec}}{unit}'


def warnings_for(run, a):
    out = []
    if run['changed']:
        out.append('settings changed mid-run, so do not compare it with other runs')
    if a['top'] >= RAISED_MPS:
        out.append(f"wheels reached {a['top']:.1f} m/s: if they were raised, ignore rolling and turning")
    if run.get('trip'):
        out.append('the motors were shut off by a safety trip')
    if a['still_s'] < 5:
        out.append('under 5 s of standing still, so the shaking figure is weak')
    if a['imu_faults']:
        out.append(f"{a['imu_faults']:.0f} new IMU bus errors")
    if a['link_errors']:
        out.append(f"{a['link_errors']} new motor-controller link errors")
    if a['gap'] > 0.5:
        out.append(f"a {a['gap']:.1f} s gap in the log")
    if a['wheel_ratio'] is not None and not 0.8 <= a['wheel_ratio'] <= 1.25:
        out.append('the wheels run at clearly different speeds')
    if run['ended'] != 'disarmed':
        out.append('the log ended while the robot was still armed')
    return out


def print_run(n, run, a):
    h, m, s = run['start']
    print(f"\nRun {n}  {h}:{m}:{s[:2]}  {a['seconds']:.0f} s armed")
    print('  Settings  ' + '  '.join(f'{k} {run["settings"][k]}' for k in SETTING_KEYS if k in run['settings']))
    for key, values in run['changed'].items():
        print(f"  Changed   {key}: {' -> '.join(values)}")
    print(f"  Still     longest {a['still_s']:.0f} s: shake {fmt(a['still_shake'], '.2f', ' deg/s')} RMS, "
          f"angle +/-{fmt(a['still_angle'], '.3f', ' deg')}, motor command {fmt(a['still_out'], '.2f', ' A')} RMS")
    print(f"  Peaks     lean error {a['peak_err']:.1f} deg, command {a['peak_out']:.2f} A, speed {a['top']:.2f} m/s")
    rolls = sorted(a['rolls'], key=lambda e: -abs(e['dist']))
    print(f"  Rolling   {len(rolls)} rolls" + (''.join(
        f"\n              +{e['t'] - run['rows'][0]['t']:.0f} s: {e['dist']:+.2f} m, up to {e['top']:.2f} m/s"
        for e in rolls[:4])))
    print(f"  Turning   net {a['turn_net']:+.0f} deg, range {a['turn_range']:.0f} deg; "
          f"left/right speed {fmt(a['wheel_ratio'], '.2f', 'x')} ({a['wheel_pairs']} readings)")
    print(f"  Sensor    slowest second: IMU {fmt(a['imu_min'], '.0f', '/s')}, gyro {fmt(a['gyro_min'], '.0f', '/s')}; "
          f"new errors {fmt(a['imu_faults'], '.0f')}; motor link errors {fmt(a['link_errors'], 'd')}")
    if a['poll']:
        print(f"  Wheels    speed updates L {fmt(a['poll'][0], '.0f')}/s R {fmt(a['poll'][1], '.0f')}/s, "
              f"wheel match learned {fmt(a['poll'][2], '+.3f', ' A')}")
    print(f"  Ended     {run.get('trip') or run['ended']}")
    for t, text in run['events'][:6]:
        if text != run.get('trip'):
            print(f"  Event     +{t - run['rows'][0]['t']:.1f} s: {text[:110]}")
    if len(run['events']) > 6:
        print(f"  Event     ...and {len(run['events']) - 6} more")
    for w in warnings_for(run, a):
        print(f'  CHECK     {w}')


def print_comparison(results):
    print('\nComparison')
    print(f"  {'run':<14}{'armed':>6}{'Kp':>6}{'Kd':>7}{'vel':>5}{'yaw':>5}{'still':>7}{'shake':>7}"
          f"{'top m/s':>9}{'longest m':>11}{'turn deg':>10}{'L/R':>6}  ended")
    for run, a in results:
        s = run['settings']
        h, m, sec = run['start']
        longest = max((abs(e['dist']) for e in a['rolls']), default=0.0)
        mark = '*' if run['changed'] else ''
        print(f"  {h}:{m}:{sec[:2]}{mark:<6}{a['seconds']:>6.0f}{s.get('Kp', '?'):>6}{s.get('Kd', '?'):>7}"
              f"{'on' if s.get('VelLoop') == '1' else 'off':>5}{s.get('Yaw', '?').lower():>5}"
              f"{a['still_s']:>7.0f}{fmt(a['still_shake'], '.2f', missing='-'):>7}{a['top']:>9.2f}{longest:>11.2f}"
              f"{a['turn_range']:>10.0f}{fmt(a['wheel_ratio'], '.2f', missing='-'):>6}  "
              f"{'TRIP' if run.get('trip') else run['ended']}")
    if any(run['changed'] for run, _ in results):
        print('  * settings changed during this run')


# --- 500 Hz recording -----------------------------------------------------------

def load_fast(path):
    with open(path, encoding='utf-8') as f:
        info = f.readline().lstrip('# ').strip()
        rows = [{k: number(v) for k, v in r.items()} for r in csv.DictReader(f)]
    return info, rows


def dominant_hz(values, dt, low=1.0, high=45.0, step=0.5):
    """Strongest frequency and its share of the total variation."""
    n = len(values)
    if n * dt < 2.0:
        return None, None
    mean = sum(values) / n
    x = [v - mean for v in values]
    total = sum(v * v for v in x)
    if total <= 1e-9:
        return None, None
    best = (0.0, None)
    for i in range(int((high - low) / step) + 1):
        hz = low + i * step
        c = 2.0 * math.cos(2 * math.pi * hz * dt)
        s1 = s2 = 0.0
        for v in x:                       # Goertzel
            s1, s2 = v + c * s1 - s2, s1
        power = s1 * s1 + s2 * s2 - c * s1 * s2
        best = max(best, (power, hz))
    return best[1], min(1.0, 2.0 * best[0] / (n * total))


def updates_per_s(rows, key, seconds):
    fresh = sum((int(b[key]) - int(a[key])) % 256 for a, b in zip(rows, rows[1:]))
    return fresh / seconds if seconds > 0 else 0.0


def report_fast(path):
    info, rows = load_fast(path)
    print(f'\n{Path(path).name}  (500 Hz)\n  {info}')
    armed = [r for r in rows if r['armed'] == 1]
    if len(armed) < 100:
        print('  Less than 0.2 s with the motors on.')
        return
    dt = [b['t_s'] - a['t_s'] for a, b in zip(rows, rows[1:])]
    seconds = armed[-1]['t_s'] - armed[0]['t_s']
    print(f"  Timing    {seconds:.1f} s armed, sample spacing {median(dt) * 1000:.2f} ms, worst {max(dt) * 1000:.2f} ms")
    print(f"  Updates   IMU {updates_per_s(armed, 'rv_seq', seconds):.0f}/s, gyro {updates_per_s(armed, 'gyro_seq', seconds):.0f}/s, "
          f"wheels L {updates_per_s(armed, 'left_seq', seconds):.0f}/s R {updates_per_s(armed, 'right_seq', seconds):.0f}/s")
    if None in [r['gyro_dps'] for r in armed]:
        print('  Shake     skipped: invalid gyro samples')
        return
    # Longest stretch with both wheels stopped, up to 5 s. A recording that starts at
    # arming also includes the current ramp, so skip that second.
    settled = armed if len(rows) >= 10000 else [r for r in armed if r['t_s'] >= ARM_SETTLE_S]
    best, cur = [], []
    for r in settled + [None]:
        if r and max(abs(r['vel_left_mps'] or 0), abs(r['vel_right_mps'] or 0)) < STILL_MPS:
            cur.append(r)
            continue
        best, cur = max(best, cur, key=len), []
    for label, part in (('Still', best[:2500]), ('Whole run', armed)):
        if len(part) < 1000:
            print(f'  {label:<9} under 2 s of data')
            continue
        gyro = [r['gyro_dps'] for r in part]
        hz, share = dominant_hz(gyro, 0.002)
        cmd = [(r['cmd_left_a'] + r['cmd_right_a']) / 2 for r in part]
        print(f"  {label:<9} shake {rms(gyro):.2f} deg/s RMS, strongest near {fmt(hz, '.1f', ' Hz')} "
              f"({fmt(share, '.0%')} of it), command {spread(cmd):.2f} A RMS")


# --- Command line -----------------------------------------------------------------

def resolve(name, log_dir):
    path = Path(name)
    if path.is_file():
        return path
    matches = sorted(p for p in log_dir.glob('*') if name in p.name and p.name.startswith(('robot_log_', 'fast_')))
    if not matches:
        sys.exit(f'No log matches "{name}" in {log_dir}')
    return matches[-1]


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('logs', nargs='*', help='file paths, or part of a file name such as 173023')
    p.add_argument('--last', type=int, default=1, metavar='N', help='use the newest N robot logs (default 1)')
    p.add_argument('--min-seconds', type=float, default=1.0, help='skip armed stretches shorter than this')
    p.add_argument('--log-dir', type=Path, default=LOG_DIR)
    args = p.parse_args(argv)

    if args.logs:
        paths = [resolve(n, args.log_dir) for n in args.logs]
    else:
        paths = sorted(args.log_dir.glob('robot_log_*.txt'))[-max(1, args.last):]
        if not paths:
            sys.exit(f'No robot logs in {args.log_dir}')

    results = []
    for path in paths:
        if path.suffix == '.csv':
            report_fast(path)
            continue
        runs, saw_arm = load_runs(path)
        print(f'\n=== {path.name} ===')
        if not saw_arm:
            print('No armed/disarmed status in this log. For logs before Dec 27, use log_evaluator.py.')
            continue
        kept = [(r, analyze(r)) for r in runs if len(r['rows']) > 1]
        short = [r for r, a in kept if a['seconds'] < args.min_seconds]
        kept = [(r, a) for r, a in kept if a['seconds'] >= args.min_seconds]
        if not kept:
            print('The motors were never armed for long enough to report.')
        for n, (run, a) in enumerate(kept, 1):
            print_run(n, run, a)
        if short:
            print(f'\n({len(short)} armed stretches under {args.min_seconds:g} s skipped)')
        results += kept
    if len(results) > 1:
        print_comparison(results)
    if results:
        print('\nNot visible in a log: pushes, catches, slack running out, or raised wheels. Write those down.')


if __name__ == '__main__':
    main()
