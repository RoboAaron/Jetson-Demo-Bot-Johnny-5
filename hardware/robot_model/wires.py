"""Wire runs between the parts: shapes, checks and the cut list (WIRES.md). Paths are in robot.yaml."""
import numpy as np

OD = {10: 5.5, 12: 4.5, 14: 3.8, 16: 3.0, 18: 2.3, 26: 1.5}      # silicone wire, mm outside. Smallest size covers 24-26 AWG
BUNDLE = {1: 1.0, 2: 2.0, 3: 2.15, 4: 2.4, 5: 2.7, 6: 3.0}       # outside of a twisted bundle, in wire diameters
USB_D, USB_BEND = 4.5, 13.5
CLEAR = 1.0                                                        # least gap to any part, mm
END = 14.0                                                         # the ends touch what they connect to


def size(w):
    """(outside diameter, tightest bend radius)"""
    if w['wire'] == 'usb':
        return USB_D, USB_BEND
    d = OD[w['wire']]
    return d * BUNDLE[w['n']], 3 * d


def runs(w):
    """[('line', a, b) or ('arc', a, middle, b)] with rounded corners, and the corners that are too tight."""
    P = [np.array(p, float) for p in w['path']]; r = size(w)[1]; out, tight, start, used = [], [], P[0], 0.0
    for a, b, c in zip(P, P[1:], P[2:]):
        u, v = (b - a) / np.linalg.norm(b - a), (c - b) / np.linalg.norm(c - b)
        ang = np.arccos(np.clip(u @ v, -1, 1)); t = r * np.tan(ang / 2)
        room_in = np.linalg.norm(b - a) - used; last = c is P[-1]; room_out = np.linalg.norm(c - b) * (1 if last else .5)
        if t > min(room_in, room_out) + .05:
            t2 = min(room_in, room_out) * .98; tight.append((b.tolist(), round(t2 / np.tan(ang / 2), 1))); t = t2
        p, q = b - u * t, b + v * t; mid = (v - u) / np.linalg.norm(v - u); rr = t / np.tan(ang / 2)
        m = b + mid * (rr / np.cos(ang / 2) - rr)
        if np.linalg.norm(p - start) > 1e-3:
            out.append(('line', start, p))
        out.append(('arc', p, m, q)); start, used = q, t
    if np.linalg.norm(P[-1] - start) > 1e-3:
        out.append(('line', start, P[-1]))
    return out, tight


def points(w, step=2.0):
    pts = []
    for s in runs(w)[0]:
        if s[0] == 'line':
            n = max(2, int(np.linalg.norm(s[2] - s[1]) / step) + 1); t = np.linspace(0, 1, n)[:, None]; pts.append(s[1] * (1 - t) + s[2] * t)
        else:
            t = np.linspace(0, 1, 7)[:, None]; a, m, b = s[1:]          # quadratic through the three points: within 0.1 mm at these sizes
            pts.append(a * (1 - t) * (1 - 2 * t) + m * 4 * t * (1 - t) + b * t * (2 * t - 1))
    return np.concatenate(pts)


def solid(w):
    import cadquery as cq
    V = lambda p: cq.Vector(*map(float, p)); segs = runs(w)[0]
    e = [cq.Edge.makeLine(V(s[1]), V(s[2])) if s[0] == 'line' else cq.Edge.makeThreePointArc(V(s[1]), V(s[2]), V(s[3])) for s in segs]
    a = np.array(w['path'][0], float); d = np.array(w['path'][1], float) - a
    return cq.Workplane(cq.Plane(V(a), normal=V(d))).circle(size(w)[0] / 2).sweep(cq.Workplane(obj=cq.Wire.assembleEdges(e)))


def length(w):
    p = points(w); return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())


def cut(w):
    """Drawn length plus 15 % for slack and 60 mm for terminals and a service loop."""
    return int(np.ceil((length(w) * 1.15 + 60) / 10) * 10)


def crossings(R, w):
    """[(plate, x, y)] where the wire goes through a plate."""
    p = points(w, .5); out = []
    for n, pl in R['plates'].items():
        z = pl['top'] - pl['t'] / 2; s = p[:, 2] > z
        for i in np.nonzero(s[:-1] != s[1:])[0]:
            if abs(p[i, 0]) < pl['x'] / 2 and abs(p[i, 1]) < pl['y'] / 2:
                out.append((n, float(p[i, 0]), float(p[i, 1])))
    return out


def check(R, meshes):
    """Problems with the wires, in words. meshes: every part except the wires."""
    import trimesh
    W = R['wires']; pts = {n: points(w) for n, w in W.items()}; bad = []; near = {}
    for n, w in W.items():
        d, r = size(w); p = pts[n]; run = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])
        free = p[(run > END) & (run < run[-1] - END)]
        bad += [f'{n}: bend at {c} has radius {got}, needs {r:g} mm' for c, got in runs(w)[1]]
        for pl, x, y in crossings(R, w):
            fit = [h for h in R['cable_holes'] if h['plate'] == pl and np.hypot(h['at'][0] - x, h['at'][1] - y) + d / 2 <= h['inside'] / 2]
            if not fit:
                bad.append(f'{n}: no cable hole in the {pl} plate at x {x:.0f}, y {y:.0f}')
        for m, t in meshes.items():
            q = free[((free > t.bounds[0] - d) & (free < t.bounds[1] + d)).all(axis=1)]
            if m.startswith('plate_') and len(q):
                q = np.array([v for v in q if not any(h['plate'] == m[6:] and np.hypot(h['at'][0] - v[0], h['at'][1] - v[1]) <= h['inside'] / 2 for h in R['cable_holes'])])
            if not len(q):
                continue
            gap = trimesh.proximity.closest_point(t, q)[1].min() - d / 2
            if gap < CLEAR or (t.is_watertight and t.contains(q).any()):
                bad.append(f'{n}: hits or nearly touches {m} ({gap:.1f} mm)')
    names = list(W)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            dist = np.linalg.norm(pts[a][:, None] - pts[b][None], axis=2); gap = dist.min() - (size(W[a])[0] + size(W[b])[0]) / 2
            if gap < 0:
                k = np.unravel_index(dist.argmin(), dist.shape); bad.append(f'{a} and {b} overlap near {np.round(pts[a][k[0]]).astype(int).tolist()}')
            if 'imu' in (a, b):
                o = b if a == 'imu' else a
                if W[o]['group'] in ('power', 'motor'):
                    near[o] = gap
    return bad, near


def write_md(R, path):
    kind = {'usb': 'USB cable'}
    L = ['# Wires and cable holes', '', '_Made by `build.py` from `robot.yaml`. Do not edit this file._', '',
         '![Wires](out/wiring_3d.png)', '', 'Cut length = drawn path + 15% + 60 mm for terminals and a service loop. **Cut only after the deck heights are measured.**', '',
         '| Wire | From | To | Type | Cut length | Goes through |', '|---|---|---|---|---|---|']
    for w in R['wires'].values():
        t = kind.get(w['wire']) or f"{w['n']} x {'24-26' if w['wire'] == 26 else w['wire']} AWG" + (', twisted' if w['n'] > 1 else '')
        th = ', '.join(dict.fromkeys(f'{c[0]} plate' for c in crossings(R, w))) or 'Stays on its level'
        L.append(f"| {w['name']}{' (planned)' if w.get('planned') else ''} | {w['from']} | {w['to']} | {t} | {w.get('fixed') or f'{cut(w)} mm ({cut(w) / 25.4:.0f} in)'} | {th} |")
    L += ['', '## Cable holes', '', 'All are 19 mm (3/4 in) with a rubber grommet, so one step bit does them all. x is forward and y is left of the plate centre.', '',
          '| Plate | x, y (mm) | For |', '|---|---|---|']
    L += [f"| {h['plate']} | {h['at'][0]:g}, {h['at'][1]:g} | {h['for']} |" for h in R['cable_holes']]
    path.write_text('\n'.join(L) + '\n')
