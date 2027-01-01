#!/usr/bin/env python3
"""Builds the Johnny-5 robot model from robot.yaml. Every part stays a separate, named part.

  python3 build.py              out/johnny5.glb, out/overview.png, PARTS.md, fit-check coupons, and overlap checks
  python3 build.py step         also out/johnny5.step, for Onshape, Fusion or FreeCAD (large, not in git)
  python3 build.py private      the real Jetson in place of the simple shape, in out/private/. Needs import_jetson.py first. Never goes in git
  python3 build.py templates    drill templates and DXF for each plate. Marked DRAFT until every hole is confirmed

Needs: pip install cadquery trimesh pyyaml matplotlib fast_simplification
"""
import gzip, sys, tempfile
from pathlib import Path
import cadquery as cq
import numpy as np
import trimesh
import robot_data, wires  # noqa: E401

HERE = Path(__file__).resolve().parent
OUT = HERE / 'out'
sys.path.insert(0, str(HERE.parent / 'electronics_stack'))
import electronics_stack as es  # noqa: E402
import isolator_mount as im  # noqa: E402
import layout_check  # noqa: E402

R = robot_data.load()
TRUSTED = {'measured', 'datasheet', 'design'}
VESA = 75.0                      # OAK-D Pro rear M4 holes, Luxonis datasheet
LIDAR_HOLES = [(-23.4, -8.62), (23.4, -8.62), (0.0, 23.3)]            # STL-19P datasheet: 46.8 wide, 31.92 deep
IMU_HOLES = [(sx * 10.16, sy * 8.89) for sx in (1, -1) for sy in (1, -1)]   # Adafruit 4754, 0.8 x 0.7 in
JETSON_HOLES = [(x, y) for x in (46.0, -46.0) for y in (46.5, -32.5)]      # its four M2.5 case screws, NVIDIA's model. 40-pin side toward +x
STACK_HOLES = [(es.wood_x, 0), (-es.wood_x, 0), (0, es.wood_y), (0, -es.wood_y)]
COLOR = {'plate': (170, 178, 188), 'wood': (214, 178, 120), 'lexan': (120, 190, 230, 110), 'printed': (232, 120, 40), 'board': (30, 120, 70), 'tire': (40, 40, 44),
         'box': (90, 100, 170), 'shell': (105, 108, 114), 'metal': (130, 130, 135), 'carbon': (55, 55, 60),
         'power': (205, 40, 40), 'motor': (225, 150, 0), 'signal': (20, 130, 200)}


def box(size, at):
    return cq.Workplane('XY').box(*size).translate(tuple(at))


def cyl(d, h, at=(0, 0, 0)):
    return cq.Workplane('XY').circle(d / 2).extrude(h).translate(tuple(at))


def load_step(name):
    p = HERE / 'vendor' / name
    if p.suffix != '.gz':
        return cq.importers.importStep(str(p))
    with tempfile.NamedTemporaryFile(suffix='.step') as f:
        f.write(gzip.decompress(p.read_bytes())); f.flush()
        return cq.importers.importStep(f.name)


def turned(pts, deg, at):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return [(round(x * c - y * s + at[0], 3), round(x * s + y * c + at[1], 3)) for x, y in pts]


def jetson(p):
    """Simple shape drawn here from the outside sizes: a box, hollow below, open under the buttons. 40-pin side toward +x, buttons toward +y."""
    x, y, h = p['box']
    s = box((x, y, h), (0, 0, h / 2)).cut(box((75, y - 4, 21), (0, 0, 10.5))).cut(box((41, 6, 15.5), (0, y / 2, 7.75)))
    s = s.union(box((34, 1.6, 6), (-1, y / 2 + .3, 20)))
    for a, b in JETSON_HOLES:                                                    # wells for the case screws: seat 21.5 up, clear to 66
        s = s.cut(cyl(6, 21.5, (a, b, 0))).cut(cyl(2.9, 66, (a, b, 0)))
    return s.translate(tuple(p['at']))


def jetson_screws(p):
    """Long M2.5 screws from under the middle plate, in place of the Jetson's own case screws."""
    x, y, z = p['at']; t = R['plates']['middle']['t']
    return {f'jetson_screw_{i + 1}': cyl(2.5, p['screw'], (x + a, y + b, z - t)).union(cyl(5, 2, (x + a, y + b, z - t - 2))) for i, (a, b) in enumerate(JETSON_HOLES)}


def real_jetson(p):
    """{name: shape} from import_jetson.py, each part separate."""
    f = sorted((HERE / 'vendor' / 'private' / 'jetson').glob('*.step'))
    if not f:
        sys.exit("No Jetson parts found. Run import_jetson.py on NVIDIA's STEP file first")
    return {f'jetson_{q.stem}': cq.importers.importStep(str(q)).translate(tuple(p['at'])) for q in f if 'case_screw' not in q.name}        # long screws replace those


def holes_for(plate):
    """[(x, y, diameter, what for, pattern ok, position ok)]"""
    out = []
    for h in R['holes']:
        if plate not in h['plate']:
            continue
        src = h.get('from')
        if src:
            p = R['parts'][src]
            pts = turned({'jetson': JETSON_HOLES, 'stack': STACK_HOLES, 'isolator_mount': im.HOLES, 'lidar': LIDAR_HOLES, 'imu': IMU_HOLES}[src], p.get('turn', 0), p['at'])
        else:
            pts = [tuple(q) for q in h['at']]
        out += [(x, y, h['d'], h['for'], h['pattern'] in TRUSTED, h['place'] in TRUSTED) for x, y in pts]
    out += [(*h['at'], 19.0, 'cable holes', True, False) for h in R['cable_holes'] if h['plate'] == plate]
    return out


def plate(name):
    p = R['plates'][name]
    s = box((p['x'], p['y'], p['t']), (0, 0, p['top'] - p['t'] / 2)).edges('|Z').fillet(6)
    for x, y, d, *_ in holes_for(name):
        s = s.cut(cyl(d, p['t'] + 2, (x, y, p['top'] - p['t'] - 1)))
    if 'cutout' in p:
        s = s.cut(box((*p['cutout'], p['t'] + 2), (0, 0, p['top'] - p['t'] / 2)))
    return s


def frame():
    """What holds the plates apart: threaded rods with nuts on the wood robot, or standoffs and Lexan sides on the planned one."""
    P, out = R['plates'], {}
    if 'rods' in R:
        q = R['rods']; lo = layout_check.under(P['lower']) - q['below']; hi = P['upper']['top'] + q['above']
        for i, (x, y) in enumerate(R['holes'][0]['at']):
            s = cyl(q['d'], hi - lo, (x, y, lo))
            for p in P.values():
                for z in (p['top'], layout_check.under(p) - 5.5):
                    s = s.union(cq.Workplane('XY').polygon(6, q['nut']).extrude(5.5).translate((x, y, z)))
            out[f'rod_{i + 1}'] = ('frame', 'metal', s)
        return out
    low = P['lower']
    for bay, a, b in (('low', 'lower', 'middle'), ('high', 'middle', 'upper')):
        z = P[a]['top']; h = layout_check.under(P[b]) - z
        for i, (x, y) in enumerate(R['holes'][0]['at']):
            out[f'post_{bay}_{i + 1}'] = ('frame', 'plate', cyl(R['posts']['d'], h, (x, y, z)).cut(cyl(5.1, h, (x, y, z))))      # 5.1 is the 1/4-20 tap drill
    q = R['panels']; h = layout_check.under(P['middle']) - low['top']
    for side, s in (('left', 1), ('right', -1)):
        y = s * (q['y'] + q['t'] / 2)
        out[f'panel_{side}'] = ('frame', 'lexan', box((q['x'], q['t'], h), (0, y, low['top'] + h / 2)).cut(box((q['slot'][0], 9, q['slot'][1]), (0, y, low['top'] + q['slot'][1] / 2))))
    return out


def solids():
    """{part name: (group, colour, CAD shape)}. The camera is an outline box here; the picture uses Luxonis's mesh."""
    out = {}
    for n, p in R['plates'].items():
        out[f'plate_{n}'] = ('plates', 'lexan' if 'Lexan' in p['material'] else 'wood' if 'plywood' in p['material'] else 'plate', plate(n))
    out.update(frame())
    for n, p in R['parts'].items():
        k, at = p['kind'], p['at']
        if k == 'box':
            s = box(p['box'], at)
            if 'tabs' in p:                                                      # flat screw tabs at the bottom
                s = s.union(box(p['tabs'], (at[0], at[1], at[2] - p['box'][2] / 2 + p['tabs'][2] / 2)))
            out[n] = ('electronics', 'box', s)
        elif k == 'jetson':
            out[n] = ('electronics', 'box', jetson(p))
            out.update({q: ('electronics', 'metal', v) for q, v in jetson_screws(p).items()})
        elif k == 'wheel':
            out[n] = ('wheels', 'tire', cyl(p['d'], p['w'], (0, 0, -p['w'] / 2)).edges().fillet(8).rotate((0, 0, 0), (1, 0, 0), 90).translate(tuple(at)))
        elif k == 'rod':
            out[n] = ('mast', 'carbon', cyl(p['d'], p['h'], at))
        elif k == 'imu':
            s = load_step('adafruit_4754_bno085.step')
            out[n] = ('electronics', 'board', s.translate((-12.7, -11.43, 0)).rotate((0, 0, 0), (1, 0, 0), 180).translate(tuple(at)))
        elif k == 'lidar':
            out[n] = ('sensors', 'tire', load_step('ldrobot_ld19.step').rotate((0, 0, 0), (0, 1, 0), 180).translate(tuple(at)))     # hangs upside down
        elif k == 'camera':
            out[n] = ('sensors', 'metal', box((22.9, 97, 29.5), at))
        elif k == 'stack':
            def put(s):
                return s.rotate((0, 0, 0), (0, 0, 1), p['turn']).translate(tuple(at))
            for m, s in es.parts().items():
                out[f'stack_{m}'] = ('stack', 'printed', put(s))
            b = es.boards()
            out['teensy_breakout'] = ('stack', 'board', put(b['teensy_board']))
            z = es.pcb_z + es.pcb_t + 13.0      # height of the Teensy above its breakout board is a guess
            out['teensy_4_1'] = ('stack', 'board', put(load_step('teensy41.step.gz').rotate((0, 0, 0), (0, 0, 1), 180).translate((0, 0, z))))
            for m in ('esp32', 'teensy_usb', 'esp32_usb'):
                out[m] = ('stack', 'board', put(b[m]))
        elif k == 'isolator_mount':
            put = lambda s: s.rotate((0, 0, 0), (0, 1, 0), 180 if p.get('flip') else 0).rotate((0, 0, 0), (0, 0, 1), p['turn']).translate(tuple(at))      # flip hangs it under a deck
            out[n] = ('stack', 'printed', put(im.mount()))
            out.update({m: ('stack', 'board', put(s)) for m, s in im.boards().items()})
    for n, w in R['wires'].items():
        out[f'wire_{n}'] = ('wires', w['group'], wires.solid(w))
    return out


def mesh(shape, tol=.25):
    vs = [v.tessellate(tol, .5) for v in shape.vals()]
    return trimesh.util.concatenate([trimesh.Trimesh([p.toTuple() for p in v], t, process=False) for v, t in vs])


def camera_mesh():
    m = trimesh.load(HERE / 'vendor' / 'luxonis_oak_d_pro.stl')
    m.apply_translation(-m.bounds.mean(axis=0))
    m.apply_transform([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1]])      # camera axes to robot axes
    m.apply_translation(R['parts']['camera']['at'])
    return m


def overlaps(meshes):
    """Parts that share space. Uses real CAD shapes where the bounding boxes touch."""
    n = list(meshes); bad = []
    bb = {k: (v[2].val() if v[2].size() == 1 else cq.Compound.makeCompound(v[2].vals())) for k, v in meshes.items()}
    box_ = {k: s.BoundingBox() for k, s in bb.items()}
    for i, a in enumerate(n):
        for b in n[i + 1:]:
            if a.startswith('jetson_') and b.startswith('jetson_') and 'plate' not in a + b:
                continue                                 # NVIDIA's own assembly
            p, q = box_[a], box_[b]
            if min(p.xmax, q.xmax) - max(p.xmin, q.xmin) < .05 or min(p.ymax, q.ymax) - max(p.ymin, q.ymin) < .05 or min(p.zmax, q.zmax) - max(p.zmin, q.zmin) < .05:
                continue
            v = sum(s.Volume() for s in bb[a].intersect(bb[b]).Solids())
            if v > 1:
                bad.append((a, b, round(v, 1)))
    return bad


def coupon(name, pts, d, size, label):
    s = cq.Workplane('XY').box(size[0], size[1], 2, centered=(True, True, False)).edges('|Z').fillet(3)
    s = s.faces('>Z').workplane(origin=(0, 0, 2)).pushPoints(pts).hole(d)
    s = s.cut(cq.Workplane('XY').workplane(offset=1.4).text(label, 5, 1, halign='center', valign='center'))
    (OUT / 'coupons').mkdir(parents=True, exist_ok=True)
    cq.exporters.export(s, str(OUT / 'coupons' / f'{name}.stl'), tolerance=.05)


def deck_view(meshes):
    """Top view of the middle plate, front at the top, with the distances that must be checked on the robot."""
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    p = R['plates']['middle']; B = {n: m.bounds for n, (_, m) in meshes.items()}
    fig, ax = plt.subplots(figsize=(8.5, 9)); rect = lambda x, y, w, h, **k: ax.add_patch(plt.Rectangle((x, y), w, h, **k))
    rect(-p['y'] / 2, -p['x'] / 2, p['y'], p['x'], fc='#eef0f3', ec='#444', lw=2)
    for n, c, t in (('jetson', '#8d93a1', 'Jetson\n110 x 110 mm'), ('usb_a_plugs', '#e07b20', 'USB-A'), ('barrel_plug', '#c62828', ''), ('usb_a_rear_plugs', '#e07b20', 'USB-A'), ('stack_base', '#5a9e6f', 'Teensy and ESP32 stack'),
                    ('teensy_usb', '#333', ''), ('esp32_usb', '#333', ''), ('isolator_mount', '#e0902f', ''), ('isolator_1', '#f4f4ef', ''), ('isolator_2', '#f4f4ef', '')):
        (x0, y0, _), (x1, y1, _) = B[n]; rect(-y1, x0, y1 - y0, x1 - x0, fc=c, ec='#333'); ax.text(-(y0 + y1) / 2, (x0 + x1) / 2, t, ha='center', va='center', fontsize=10)
    for x, y in R['holes'][0]['at']:
        ax.add_patch(plt.Circle((-y, x), R['posts']['d'] / 2, fc='#bbb', ec='#333'))
    for n in ('usb_teensy', 'usb_esp32'):
        q = wires.points(R['wires'][n]); ax.plot(-q[:, 1], q[:, 0], color='#1478c8', lw=4, alpha=.7)
    for x, y, d, w, *_ in holes_for('middle'):
        if w == 'Jetson':
            ax.add_patch(plt.Circle((-y, x), 2.5, fc='white', ec='#333'))
    M = B['isolator_mount']; ax.text(-M[1][1] - 2, M[0][0] - 3, 'Isolators', ha='left', va='top', fontsize=10)
    for n in ('uart_left', 'uart_right', 'iso_left', 'iso_right'):
        q = wires.points(R['wires'][n]); q = q[q[:, 2] > p['top']]; ax.plot(-q[:, 1], q[:, 0], color='#2a9d4b' if n[0] == 'i' else '#8e44ad', lw=3, alpha=.7)
    e = p['x'] / 2; J, T = B['jetson'], B['stack_base']
    ax.text(-J[1][1] + 3, J[0][0] + 3, 'Barrel plug, USB-C above it', ha='left', va='bottom', fontsize=9, color='white'); ax.text(-J[1][1] + 3, (J[0][0] + J[1][0]) / 2, 'Buttons', rotation=90, va='center', fontsize=9, color='white')
    q = wires.points(R['wires']['jetson_19v']); q = q[q[:, 2] > p['top']]; ax.plot(-q[:, 1], q[:, 0], color='#c62828', lw=4, alpha=.7)
    for a, b in ((-e, J[0][0]), (J[0][0], J[1][0]), (J[1][0], T[0][0]), (T[0][0], T[1][0]), (T[1][0], e)):
        ax.annotate('', (e + 8, a), (e + 8, b), arrowprops=dict(arrowstyle='<->', shrinkA=0, shrinkB=0)); ax.text(e + 12, (a + b) / 2, f'{b - a:.0f} mm', va='center', fontsize=11)
    ax.text(0, e + 5, 'FRONT', ha='center', weight='bold'); ax.set_title('Deck 2 from above. Plug sizes are estimates, measure before drilling', pad=14)
    ax.set_xlim(-e - 8, e + 42); ax.set_ylim(-e - 6, e + 14); ax.set_aspect('equal'); ax.axis('off')
    fig.savefig(OUT / 'deck2_top.png', dpi=130, bbox_inches='tight'); plt.close(fig)


def blockers(name):
    b = [f'missing: {m}' for m in R['missing'].get(name, [])]
    if R['plates'][name]['material_status'] != 'decided':
        b.append('material not decided')
    for w in dict.fromkeys(h[3] for h in holes_for(name)):
        h = next(q for q in holes_for(name) if q[3] == w)
        b += [f'{w}: hole pattern not confirmed'] * (not h[4]) + [f'{w}: position not confirmed'] * (not h[5])
    return b


def templates():
    """Sits on the plate and locks against the front and left edges. 3.2 mm guide holes take a 1/8 in bit."""
    d = OUT / 'templates'; d.mkdir(parents=True, exist_ok=True)
    for n, p in R['plates'].items():
        why = blockers(n); tag = 'DRAFT' if why else 'FINAL'
        t, lip, hx, hy = 4.0, 3.0, p['x'] / 2, p['y'] / 2
        s = cq.Workplane('XY').box(p['x'], p['y'], t, centered=(True, True, False))
        s = s.union(box((lip, p['y'] + lip, t + 2.5), (hx + lip / 2, lip / 2, (t + 2.5) / 2)))
        s = s.union(box((p['x'] + lip, lip, t + 2.5), (lip / 2, hy + lip / 2, (t + 2.5) / 2)))
        for x, y, *_ in holes_for(n):
            s = s.cut(cyl(3.2, t + 2, (x, y, -1)))          # large holes get a pilot hole too, then a step bit
        text = f'{n.upper()} PLATE   FRONT >\n' + ('DRAFT - DO NOT DRILL' if why else 'FINAL')
        s = s.cut(cq.Workplane('XY').workplane(offset=-.01).center(0, -62).text(text, 9, .8))       # this face is on top in use
        s = s.mirror('YZ')      # printed with the lips up, then turned over to use
        cq.exporters.export(s, str(d / f'{tag}_{n}_template.stl'), tolerance=.05)
        cq.exporters.exportDXF(plate(n).faces('>Z').wires(), str(d / f'{tag}_{n}_plate.dxf'))
        print(f'{n}: {tag}' + ''.join(f'\n    {w}' for w in why))


def parts_md(rows):
    L = ['# Parts and what still needs measuring', '', '_Made by `build.py` from `robot.yaml`. Do not edit this file._', '',
         '## Plates', '', '| Plate | Size | Material | Decided? | Height of top above axle |', '|---|---|---|---|---|']
    for n, p in R['plates'].items():
        L.append(f"| {n} | {p['x']:g} x {p['y']:g} mm (8 x 8 in) | {p['material']} | {'Yes' if p['material_status'] == 'decided' else '**No**'} | {p['top']:g} mm, {p['place']} |")
    L += ['', '## In the model', '', '| Part | Size from | Position from | Weight | Note |', '|---|---|---|---|---|']
    for p in list(R['parts'].values()) + [dict(R['posts'], name='Corner posts (8)'), dict(R['panels'], name='Lexan side panels (2)')]:
        f = lambda v: f'**{v}**' if v not in TRUSTED else v
        L.append(f"| {p['name']} | {f(p['size'])} | {f(p['place'])} | {str(p['g']) + ' g' if 'g' in p else 'about ' + str(p['g_guess']) + ' g, **guess**' if 'g_guess' in p else ''} | {p.get('note', '')} |")
    L += ['', '## Not drawn yet', '', '| Part | Planned place | Weight | Needed |', '|---|---|---|---|']
    L += [f"| {p['name']} | {p.get('zone', '')} | {str(p['g']) + ' g' if 'g' in p else ''} | {p['need']} |" for p in R['not_drawn']]
    L += ['', '## What blocks each drill template', '']
    L += [f"- **{n}:** " + '; '.join(blockers(n)) for n in R['plates']]
    L += ['', '## Layout checks', '', '_Hand calculations from estimated positions. See [LAYOUT.md](LAYOUT.md) for what they mean._', '', '| Check | Result | Goal | |', '|---|---|---|---|']
    L += [f"| {a} | {b} | {c} | {'' if ok is None else 'OK' if ok else '**No**'} |" for a, b, c, ok in rows]
    (HERE / 'PARTS.md').write_text('\n'.join(L) + '\n')


def normals(tri):
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)


def picture(meshes, wiring=False, title=None, name=None):
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = plt.figure(figsize=(15, 6.5))
    light = np.array([.5, -.45, .74])
    views = (('Body, front right', -100, 330, 18, -38), ('Body, front', -100, 330, 4, 0), ('Whole robot', -100, 1640, 6, -30))
    if wiring:
        views = (('Rear left', -40, 260, 14, 140), ('Front right', -40, 260, 14, -40))
        meshes = {n: ((*c[:3], 40) if n.startswith(('plate_', 'jetson', 'battery', 'panel')) else c, m) for n, (c, m) in meshes.items() if not n.startswith('wheel')}
    for i, (head, lo, hi, el, az) in enumerate(views):
        ax = fig.add_axes([(0, .5)[i], 0, .5, .9] if wiring else [(0, .4, .74)[i], 0, (.42, .42, .3)[i], .9], projection='3d', computed_zorder=False)
        tri, col = [], []
        for n, (c, m) in meshes.items():
            if hi < 400 and (n == 'camera' or m.bounds[0][2] > hi):
                continue
            if len(m.faces) > 9000:
                m = m.simplify_quadric_decimation(face_count=9000)
            v = m.triangles if len(m.faces) > 3000 else m.copy().subdivide_to_size(25 if hi < 400 else 120).triangles     # small triangles sort better
            if hi < 400:
                v = np.clip(v, None, [1e9, 1e9, hi])
            sh = .55 + .45 * np.clip(normals(v) @ light, 0, 1)
            a = c[3] / 255 if len(c) > 3 else 1
            tri.append(v); col.append(np.column_stack([np.outer(sh, np.array(c[:3]) / 255), np.full(len(v), a)]))
        tri, col = np.concatenate(tri), np.concatenate(col)
        e, z = np.radians(el), np.radians(az)
        eye = np.array([np.cos(e) * np.cos(z), np.cos(e) * np.sin(z), np.sin(e)])
        o = np.argsort(tri.mean(axis=1) @ eye)
        ax.add_collection3d(Poly3DCollection(tri[o], facecolors=col[o], edgecolors='none'))
        w = 115 if wiring else 175 if hi < 400 else 250
        ax.set(xlim=(-w, w), ylim=(-w, w), zlim=(lo, hi)); ax.set_box_aspect((2 * w, 2 * w, hi - lo), zoom=1.55 if hi < 400 else 1.0)
        ax.view_init(el, az); ax.set_axis_off(); ax.patch.set_visible(False); ax.set_proj_type('ortho'); ax.set_title(head)
    fig.suptitle(title or ('Wires. Red: battery power. Orange: motors. Blue: signals and USB' if wiring else 'Johnny-5 planned metal build. Positions are mostly estimates, see PARTS.md'))
    fig.savefig(OUT / (name or ('wiring_3d.png' if wiring else 'overview.png')), dpi=110, facecolor='white')


def jetson_color(n):
    return 'metal' if any(k in n for k in ('usb', 'jack', 'ethernet', 'display', 'screw', 'header', 'microsd')) else 'board' if 'board' in n else 'tire' if any(k in n for k in ('foot', 'base', 'pcie', 'fan', 'button')) else 'shell'


def main():
    global OUT
    todo = set(sys.argv[1:]); OUT.mkdir(exist_ok=True)
    if 'templates' in todo:
        return templates()
    s = solids()
    if 'private' in todo:
        OUT = OUT / 'private'; OUT.mkdir(exist_ok=True); del s['jetson']
        s.update({n: ('electronics', jetson_color(n), v) for n, v in real_jetson(R['parts']['jetson']).items()})
    bad = overlaps({n: v for n, v in s.items() if not n.startswith('wire_')})      # wires have their own check
    m = {n: (COLOR[c], camera_mesh() if n == 'camera' else mesh(shape)) for n, (_, c, shape) in s.items()}
    sc = trimesh.Scene()
    for n, (c, t) in m.items():
        t = t.simplify_quadric_decimation(face_count=12000) if len(t.faces) > 12000 else t.copy()
        t.apply_scale(.001)                                                  # GLB is in metres, y up
        t.apply_transform([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]])
        rgba = list(c) + [255] * (4 - len(c))
        t.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
            name=n, baseColorFactor=rgba, metallicFactor=.1, roughnessFactor=.7, alphaMode='BLEND' if rgba[3] < 255 else 'OPAQUE'))
        sc.add_geometry(t, node_name=n, geom_name=n)
    (OUT / 'johnny5.glb').write_bytes(sc.export(file_type='glb'))
    if 'step' in todo:
        a = cq.Assembly(name='johnny5')
        for n, (_, c, shape) in s.items():
            k = COLOR[c]; a.add(shape, name=n, color=cq.Color(*[v / 255 for v in (k + (255,))[:4]]))
        a.export(str(OUT / 'johnny5.step'))
    coupon('lidar_stl19p', LIDAR_HOLES, 2.8, (62, 58), 'LIDAR')
    f = cq.Workplane('XY').box(102, 89, 2, centered=(True, True, False)).cut(box((78, 65, 9), (0, 0, 0))).edges('|Z').fillet(3)
    f = f.faces('>Z').workplane(origin=(0, 0, 2)).pushPoints([(a, b) for a in (46, -46) for b in (39.5, -39.5)]).hole(2.9)
    f = f.cut(cq.Workplane('XY').workplane(offset=1.4).center(0, -38.5).text('JETSON  92 x 79', 6, 1, halign='center', valign='center'))
    (OUT / 'coupons').mkdir(parents=True, exist_ok=True); cq.exporters.export(f, str(OUT / 'coupons' / 'jetson_agx_orin.stl'), tolerance=.05)
    coupon('imu_bno085', IMU_HOLES, 2.8, (32, 30), 'IMU')
    coupon('camera_oak_d_pro', [(-VESA / 2, 0), (VESA / 2, 0)], 4.4, (90, 16), 'OAK-D PRO')
    rows = layout_check.checks(R, {n: t for n, (_, t) in m.items()}); picture(m); picture(m, True)
    if 'private' not in todo:
        parts_md(rows); wires.write_md(R, HERE / 'WIRES.md'); deck_view(m)
    solid_parts = {n: t for n, (_, t) in m.items() if not n.startswith('wire_')}
    tight, near = wires.check(R, solid_parts)
    print(f'{len(s)} separate parts')
    print('overlaps: none' if not bad else 'OVERLAPS:\n' + '\n'.join(f'  {a} and {b}: {v} mm3' for a, b, v in bad))
    print('wires: ' + ('all fit' if not tight else 'PROBLEMS\n  ' + '\n  '.join(tight)))
    print('nearest power or motor wire to the IMU cable: ' + ', '.join(f'{k} {v:.0f} mm' for k, v in sorted(near.items(), key=lambda q: q[1])[:2]))
    for a, b, c, ok in rows:
        print({None: '    ', True: 'ok  ', False: 'NO  '}[ok], f'{a}: {b}  ({c})')
    return 1 if bad or tight else 0


if __name__ == '__main__':
    sys.exit(main())
