#!/usr/bin/env python3
"""How long does position hold take to settle after a push, on wheels that stick like Johnny-5's?

Run from anywhere: python3 tests/firmware/measured_robot/settle.py   (needs g++, numpy; about 20 s)
Friction is matched to the 2026-12-29 23:26 floor log: about 1.0-1.3 deg of lean to break loose, 0.3-0.45 deg to
keep rolling. With the old 0.4 deg friction allowance this reproduced the real 47-122 s settling and overshoot.
Turning is not modelled, and pushes are guessed.
"""
import json, os, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
MODELS = json.loads((HERE / 'models.json').read_text())
FLOORS = {'level': {}, 'up 1 deg': {'SLOPE': 1}, 'down 1 deg': {'SLOPE': -1}, 'setpoint off 0.5 deg': {}}


def build(exe):
    t = REPO / 'tests/firmware/sim_ino'
    subprocess.run(['g++', '-O2', '-w', '-std=c++17', '-DNEWFW', f'-DTESTFILE="{t}/test_ino_simulation.cpp"', f'-I{t}/mocks',
                    f'-I{REPO}/teensy_balance_cascaded', str(HERE / 'settle_sim.cpp'), '-o', exe], check=True)


def run(exe, floor, r):
    m, off = MODELS[r['m']], r['bias'] + (.5 * r['side'] if 'setpoint' in floor else 0)
    fd, out = tempfile.mkstemp(suffix='.csv'); os.close(fd)
    args = [m['J'], r['friction'], m['delay_ms'], off, 'C', 1, r['push'], out, 1, m['flex_hz'], m['flex_gain'], m['flex_damping']]
    env = {'ONE': 1, 'TT': 135, 'FR': r['FR'], 'FC': r['FC'], 'VS': r['VS'], 'ZG': r['ZG'], **FLOORS[floor]}
    p = subprocess.run([exe, *map(str, args)], env={**os.environ, **{k: str(v) for k, v in env.items()}}, capture_output=True, text=True, timeout=60)
    d = np.loadtxt(out, delimiter=',', skiprows=1)[::25]; os.remove(out)
    if p.stderr.strip().split('\n')[-1] != 'ok': return None
    d = d[d[:, 0] >= 15]; moving = np.where(np.abs(d[:, 4]) > .03)[0]
    return (d[moving[-1], 0] - 15 if len(moving) else 0), abs(d[-1, 7])


def main():
    g = np.random.default_rng(2026); robots = [
        dict(m=k % len(MODELS), side=1 if k % 2 else -1, push=(2 if k % 3 else 3) * (1 if k % 2 else -1), friction=g.uniform(.1, .3), bias=g.uniform(-.2, .2),
             FR=g.uniform(.27, .33), FC=g.uniform(.15, .35), VS=g.uniform(.025, .035), ZG=g.uniform(.002, .004)) for k in range(48)]
    bad = 0
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(min(16, os.cpu_count() or 4)) as pool:
        exe = tmp + '/sim'; build(exe)
        for floor in FLOORS:
            o = list(pool.map(lambda r: run(exe, floor, r), robots)); up = np.array([r for r in o if r])
            within = np.mean(up[:, 1] < .15) if len(up) else 0
            bad += len(up) < len(robots) or (floor == 'level' and (within < .9 or np.median(up[:, 0]) > 30))
            print(f'{floor:<21} upright {len(up)}/{len(robots)} | settles in {np.median(up[:, 0]):.0f} s (slowest quarter over {np.percentile(up[:, 0], 75):.0f} s)'
                  f' | rests within 0.15 m: {100 * within:.0f}%, median {np.median(up[:, 1]):.2f} m')
    return bad


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
