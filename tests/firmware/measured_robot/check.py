#!/usr/bin/env python3
"""Check the measured-robot simulation against the 2026-12-29 floor results, then compare shake filters.

Run from anywhere: python3 tests/firmware/measured_robot/check.py   (needs g++, git, numpy, scipy)
models.json holds the versions of the robot that reproduced all five floor cases and their shaking frequency.
Pushes are guessed, and floor slope, turning and the 22 Hz wobble are not modelled.
"""
import json, os, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
from scipy.signal import welch

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
OLD = '3800335'  # firmware on the robot for the afternoon runs: 200 Hz commands, no shake filter
MODELS = json.loads((HERE / 'models.json').read_text())


def build(tree, exe, *flags):
    t = Path(tree)
    subprocess.run(['g++', '-O2', '-w', '-std=c++17', *flags,
                    f'-DTESTFILE="{t}/tests/firmware/sim_ino/test_ino_simulation.cpp"',
                    f'-I{t}/tests/firmware/sim_ino/mocks', f'-I{t}/teensy_balance_cascaded',
                    str(HERE / 'robot_sim.cpp'), '-o', exe], check=True)


def run(exe, m, gains, shake, kd=1.0, hz=40, push=2.0):
    fd, out = tempfile.mkstemp(suffix='.csv'); os.close(fd)
    args = [m['J'], m['friction'], m['delay_ms'], .2, gains, shake, push, out, 1,
            m['flex_hz'], m['flex_gain'], m['flex_damping'], kd, hz]
    p = subprocess.run([exe, *map(str, args)], capture_output=True, text=True, timeout=60)
    d = np.genfromtxt(out, delimiter=',', skip_header=1); os.remove(out)
    return p.stderr.strip().split('\n')[-1], d


def shaking(d):
    f, P = welch(d[:, 2], 500, nperseg=1024)
    return np.sqrt(P[(f > 42) & (f < 60)].sum() * f[1])


def main():
    with tempfile.TemporaryDirectory() as tmp:
        tar = subprocess.run(['git', '-C', str(REPO), 'archive', OLD, 'teensy_balance_cascaded', 'tests/firmware/sim_ino', 'esp32'],
                             check=True, capture_output=True).stdout
        subprocess.run(['tar', '-x', '-C', tmp], input=tar, check=True)
        old, new = tmp + '/old', tmp + '/new'
        with ThreadPoolExecutor(8) as pool:
            list(pool.map(lambda a: build(*a), [(tmp, old), (REPO, new, '-DNEWFW')]))
            cases = [('Set A, old firmware', old, 'A', 0, False), ('Set C, old firmware', old, 'C', 0, False),
                     ('Set B, old firmware', old, 'B', 0, True), ('Set C, 500 Hz, no shake filter', new, 'C', 0, True),
                     ('Set C, 500 Hz, shake filter', new, 'C', 1, False)]
            bad = 0
            for name, exe, g, s, want in cases:
                n = sum(shaking(d) > 3 for _, d in pool.map(lambda m: run(exe, m, g, s), MODELS))
                ok = n == (len(MODELS) if want else 0); bad += not ok
                print(f"{'ok ' if ok else 'BAD'} {name:<33} shakes in {n}/{len(MODELS)}, the robot {'did' if want else 'did not'}")
            print('\nSet C with each shake filter: how many shake as Kd is scaled up')
            for hz in (40, 30, 25, 20):
                row = [int(sum(shaking(d) > 3 for _, d in pool.map(lambda m: run(new, m, 'C', 1, k, hz), MODELS))) for k in (1, 1.25, 1.5, 1.75, 2, 2.5)]
                far, end, sway, fell = [], [], [], 0
                for push in (2.0, 3.5):
                    for e, d in pool.map(lambda m: run(new, m, 'C', 1, 1, hz, push), MODELS):
                        fell += e != 'ok'
                        for t0 in (15, 30, 45):
                            q = d[(d[:, 0] >= t0) & (d[:, 0] < t0 + 14)]
                            if len(q) > 6000: far.append(abs(q[:, 5]).max()); end.append(abs(q[-1, 5])); sway.append(np.std(q[-2000:, 1]))
                print(f'{hz} Hz: Kd x1/1.25/1.5/1.75/2/2.5 -> {row} | pushes: farthest {np.median(far):.2f} m, rest {np.median(end):.2f} m, '
                      f'sway at rest {np.median(sway):.2f} deg, stopped or fell {fell}/{2 * len(MODELS)}')
    return bad


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
