#!/usr/bin/env python3
"""Drive the simulated Johnny-5 from the phone: start, let go, lose the signal, and run into something.

Run from anywhere: python3 tests/firmware/measured_robot/drive.py   (needs g++, numpy; about 10 s)
The real firmware reads the real DRV lines. Friction is the sticky kind from settle.py. Turning is not modelled.
"""
import json, os, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from settle import MODELS, build

CASES = [  # name, settings, farthest it may roll after letting go (None: reported only)
    ('forward 0.1 m/s', {'DV': 100}, .35), ('back 0.1 m/s', {'DV': -100}, .35), ('forward 0.2 m/s', {'DV': 200}, .65),
    ('signal lost at 0.1 m/s', {'DV': 100, 'DL': 1}, .35), ('blocked, let go, then freed', {'DV': 100, 'DD': 5, 'HB': 14.5, 'HD': 6}, .20),
    ('up 1 deg, 0.1 m/s', {'DV': 100, 'SLOPE': 1}, None), ('down 1 deg, 0.1 m/s', {'DV': 100, 'SLOPE': -1}, None)]


def run(exe, r, env):
    m = MODELS[r['m']]
    fd, out = tempfile.mkstemp(suffix='.csv'); os.close(fd)
    args = [m['J'], r['friction'], m['delay_ms'], r['bias'], 'C', 1, 0, out, 1, m['flex_hz'], m['flex_gain'], m['flex_damping']]
    env = {'TT': 50, 'DT': 15, 'DD': 6, 'FR': r['FR'], 'FC': r['FC'], 'VS': r['VS'], 'ZG': r['ZG'], **env}
    p = subprocess.run([exe, *map(str, args)], env={**os.environ, **{k: str(v) for k, v in env.items()}}, capture_output=True, text=True, timeout=60)
    d = np.loadtxt(out, delimiter=',', skiprows=1)[::5]; os.remove(out)
    if p.stderr.strip().split('\n')[-1] != 'ok': return None
    way = np.sign(env['DV']); t, x, v = d[:, 0], d[:, 5] * way, d[:, 4] * way
    a, b = np.searchsorted(t, 15), np.searchsorted(t, 15 + env['DD'])
    return v[np.searchsorted(t, 18):b].mean(), x[b] - x[a], x[b:].max() - x[b]


def main():
    g = np.random.default_rng(7)
    robots = [dict(m=k % len(MODELS), friction=g.uniform(.1, .3), bias=g.uniform(-.2, .2), FR=g.uniform(.27, .33), FC=g.uniform(.15, .35),
                   VS=g.uniform(.025, .035), ZG=g.uniform(.002, .004)) for k in range(32)]
    bad = 0
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(min(16, os.cpu_count() or 4)) as pool:
        exe = tmp + '/sim'; build(exe)
        for name, env, limit in CASES:
            o = list(pool.map(lambda r: run(exe, r, env), robots)); up = np.array([r for r in o if r])
            ok = len(up) == len(robots) and (limit is None or up[:, 2].max() <= limit); bad += not ok
            print(f"{'ok ' if ok else 'BAD'} {name:<28} upright {len(up)}/{len(robots)} | speed {np.median(up[:, 0]):.2f} m/s | drove {np.median(up[:, 1]):.2f} m"
                  f" | rolls on {np.median(up[:, 2]):.2f} m, worst {up[:, 2].max():.2f}" + (f' (limit {limit})' if limit else ''))
    return bad


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
