"""Checks the layout in robot.yaml against what the robot must do. build.py runs this and puts the result in PARTS.md.

These are hand calculations from estimated positions. They compare layouts, they do not prove one works.
"""
import numpy as np

WHEEL_R = 83.0
LIDAR = {'h': 35.0, 'beam': 27.2, 'half': 6.0}     # STL-19P datasheet: height, beam height above its base. half = beam plus window, rounded up
RHO = {'aluminum': 2.70e-3, 'Lexan': 1.20e-3}      # g/mm3
E_STEEL, E_ALU, G_LEXAN = 200e3, 69e3, 850                       # N/mm2


def under(p):
    return p['top'] - p['t']


def plate_g(p):
    return p['x'] * p['y'] * p['t'] * next(v for k, v in RHO.items() if k in p['material'])


def masses(R):
    """[(name, grams, x, z)] for everything above the axle that has a weight, plus plates."""
    out = [(n, p.get('g', p.get('g_guess', 0)), p['at'][0], p.get('cg_z', p['at'][2])) for n, p in R['parts'].items() if not n.startswith('wheel')]
    out += [(f'plate_{n}', plate_g(p), 0, p['top'] - p['t'] / 2) for n, p in R['plates'].items()]
    return [m for m in out if m[1]]


def blocked(R, meshes):
    """{part: directions it covers, in tenths of a degree}, from the real shapes."""
    c = np.array(R['parts']['lidar']['at']); z = c[2] - LIDAR['beam']; out = {}
    for n, m in meshes.items():
        if n == 'lidar' or m.bounds[0][2] > z + LIDAR['half'] or m.bounds[1][2] < z - LIDAR['half']:
            continue
        hit = set()
        for dz in (-LIDAR['half'] + .1, 0, LIDAR['half'] - .1):
            s = m.section(plane_origin=[0, 0, z + dz], plane_normal=[0, 0, 1])
            for a, b in ([] if s is None else [q for d in s.discrete for q in zip(d[:-1], d[1:])]):
                t = np.linspace(0, 1, 9)[:, None]
                q = a[:2] * (1 - t) + b[:2] * t - c[:2]
                ang = np.degrees(np.unwrap(np.arctan2(q[:, 1], q[:, 0])))
                hit |= {int(round(v * 10)) % 3600 for v in np.arange(ang.min(), ang.max() + .05, .1)}
        if hit:
            out[n] = hit
    return out


def racking_hz(L, kg, od, bore=0, rod=False, panels=None):
    """Sideways shake of a deck on four posts with perfectly stiff ends. Real joints are softer, so the real figure is lower."""
    d = od * .8 if rod else od                                                  # a threaded rod is only as thick as its thread root
    ei = (E_STEEL if rod else E_ALU) * np.pi * (d ** 4 - bore ** 4) / 64
    k = 4 * 12 * ei / L ** 3                                                    # N/mm
    if panels:
        k += 2 * G_LEXAN * panels['t'] * (panels['x'] - panels['slot'][0]) / L  # shear of the part beside the slot
    return float(np.sqrt(k * 1000 / kg) / (2 * np.pi))


def checks(R, meshes):
    P, parts = R['plates'], R['parts']; lo, mid, up = P['lower'], P['middle'], P['upper']; rows = []
    add = lambda what, value, need, ok: rows.append((what, value, need, ok))
    base = parts['lidar']['at'][2]; tip = base - LIDAR['h']; beam = base - LIDAR['beam']
    tall = {n: m.bounds[1][2] for n, m in meshes.items() if not n.startswith('wire_') and m.bounds[0][2] >= mid['top'] - 5 and m.bounds[1][2] < up['top'] - up['t'] and n != 'lidar'}
    n = max(tall, key=tall.get)
    add('LiDAR beam above the floor', f'{beam + WHEEL_R:.0f} mm ({(beam + WHEEL_R) / 25.4:.1f} in)', 'Things lower than this need the camera', None)
    add('Tallest thing under the LiDAR', f'{n}, {tip - tall[n]:.0f} mm below its tip', '5 mm or more', tip - tall[n] >= 5)
    add('Gap between middle and upper plates', f"{under(up) - mid['top']:.0f} mm", 'Jetson 71.65 + LiDAR 35 + 5 = 112 mm or more', under(up) - mid['top'] >= 111.65)
    below = 40 + 22 + R['parts']['buck']['box'][2] + 3
    lower_gap = under(mid) - lo['top']
    add('Gap between lower and middle plates', f'{lower_gap:.0f} mm ({lower_gap / 25.4:.1f} in)', f'{below:.0f} mm or more: batteries 40, wires 22, buck converter 32, mounting 3', lower_gap >= below - .1)
    b = blocked(R, meshes); is_post = lambda k: k.startswith('post_')
    posts = set().union(*(v for k, v in b.items() if is_post(k)))
    other = {k: len(v - posts) / 10 for k, v in b.items() if not is_post(k) and len(v - posts) > 5}     # in line with a post costs nothing
    add('LiDAR view blocked by the posts', f'{len(posts) / 10:.0f} of 360 deg', 'Under 30 deg', len(posts) < 300)
    add('LiDAR view blocked by anything else', ', '.join(f'{k} {v:.0f} deg' for k, v in other.items()) or 'Nothing', 'Nothing', not other)
    slen, smin, smax = R['parts']['jetson']['screw'], mid['t'] + 48, mid['t'] + 60          # thread is 45.6 to 48 above the deck, the cover's inside is at 66.3
    add('Jetson screw length, under the head', f'{slen} mm', f"{smin:.0f} to {smax:.0f} mm for a {mid['t']:g} mm plate", smin <= slen <= smax)
    hx, hy = mid['x'] / 2 + .05, mid['y'] / 2 + .05
    past = [n for n, m in meshes.items() if (n.startswith('wire_') or 'plug' in n or n.startswith('jetson') or n in ('teensy_usb', 'esp32_usb')) and not n.startswith(('wire_motor', 'wire_hall'))
            and (np.abs(m.bounds[:, 0]).max() > hx or np.abs(m.bounds[:, 1]).max() > hy)]
    add('Plugs and cables past the edge of the plates', ', '.join(past) or 'None', 'None', not past)
    for d in (1.5, 3, 8):
        add(f'Leaning {d:g} deg, LiDAR sees the floor at', f'{(beam + WHEEL_R) / 1000 / np.tan(np.radians(d)):.1f} m', 'Software must ignore it', None)
    m = masses(R); mx = sum(g * x for _, g, x, _ in m) / 1e6; mz = sum(g * z for _, g, _, z in m) / 1e6
    add('Forward/back offset', f'{np.degrees(np.arctan2(mx, mz)):+.1f} deg of lean', 'Within 1 deg, then trim by sliding the batteries', abs(np.degrees(np.arctan2(mx, mz))) <= 1)
    add('Balance moment', f'{mz:.2f} kg m', 'Prototype measured 0.76. More is better for braking', None)
    for bumper in (0, R['bumper']):
        px, pz = lo['x'] / 2 + bumper, under(lo)
        lean = np.degrees(np.arcsin(WHEEL_R / np.hypot(px, pz)) - np.arctan2(-pz, px))
        add('Lean when the lower plate touches the floor' if not bumper else f'Lean when a {bumper:g} mm bumper touches the floor', f'{lean:.0f} deg', 'More than the 25 deg cutoff', lean > 25)
    depth = lo['x'] + 2 * R['bumper']
    add('Depth with bumpers on', f'{depth:.0f} mm ({depth / 25.4:.1f} in)', '9.0 in outside limit on most airlines', depth <= 228.6)
    add('Depth with bumpers off', f"{lo['x'] / 25.4:.1f} in", 'Measure the inside of your bag', None)
    g = {n: k for n, k, *_ in m}; top = sum(v for k, v in g.items() if k in ('plate_upper', 'mast', 'camera', 'lidar'))
    midg = top + sum(v for k, v in g.items() if k in ('plate_middle', 'jetson', 'esc', 'stack', 'buck'))
    od = R['posts']['d']
    lb, ub = under(mid) - lo['top'], under(up) - mid['top']
    for what, hz in (('lower bay, old bare 1/4 in rods', racking_hz(lb, midg / 1000, 6.35, rod=True)), ('lower bay, posts', racking_hz(lb, midg / 1000, od, 5.1)),
                     ('lower bay, posts and side panels', racking_hz(lb, midg / 1000, od, 5.1, panels=R['panels'])),
                     ('upper bay, old bare 1/4 in rods', racking_hz(ub, top / 1000, 6.35, rod=True)), ('upper bay, posts', racking_hz(ub, top / 1000, od, 5.1))):
        last = 'old' not in what
        add(f'Deck sway, {what}', f'{hz:.0f} Hz at best', 'Above 100 Hz' if last else 'For comparison', hz > 100 if last else None)
    return rows
