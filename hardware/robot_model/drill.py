#!/usr/bin/env python3
"""Turns decks.yaml into what is needed to drill, tap and assemble the three metal decks.

  python3 drill.py     ASSEMBLY.md, out/drill/: full-size drill sheets (PDF and PNG), printable drill guides and tap guide (STL), deck outlines (DXF), and decks.glb

Everything for a deck is marked DRAFT until every hole on it is confirmed and nothing on it is left to measure.
"""
import sys
from pathlib import Path
import cadquery as cq
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
import trimesh
import yaml
import build as b
import robot_data

HERE = Path(__file__).resolve().parent
OUT = b.OUT / 'drill'
D = yaml.safe_load((HERE / 'decks.yaml').read_text())
E = 101.6                                                         # half of 8 in
GUIDE = 2.1                                                       # guide hole for a 5/64 in (2.0 mm) bit: smaller than every finished hole
DECK = {'lower': 'Deck 1', 'middle': 'Deck 2', 'upper': 'Deck 3'}
#        clear hole, tap drill (mm), in words
SIZE = {'M2.5': (3.0, 2.05, '3.0 mm', '2.05 mm (#46)'), 'M3': (3.4, 2.5, '3.4 mm (#29)', '2.5 mm (#39)'),
        'M4': (4.5, 3.3, '4.5 mm (#16)', '3.3 mm (#30)'), 'M5': (5.5, 4.2, '5.5 mm (7/32 in)', '4.2 mm (#19)'), '1/4-20': (6.75, 5.1, '17/64 in (6.75 mm)', '5.1 mm (#7)')}
TAP_OD = {'M2.5': 2.5, 'M3': 3.0, 'M4': 4.0, 'M5': 5.0, '1/4-20': 6.35}
LENGTHS = {'M2.5': (4, 5, 6, 8, 10, 12, 16, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65), 'M3': (4, 5, 6, 8, 10, 12, 16, 20)}
CSK = {'M2.5': 5.2, 'M3': 6.2}


def merge(R):
    """The wood robot's layout on metal plates and standoffs."""
    for n, p in D['plates'].items():
        R['plates'][n] = dict(R['plates'][n], x=2 * E, y=2 * E, material='3 mm aluminum', **p); R['plates'][n].pop('cutout', None)
    del R['rods']; R['posts'] = D['posts']; R['holes'] = [dict(R['holes'][0], at=D['posts']['at'])]
    for n, (x, y) in D['move'].items():
        R['parts'][n]['at'][:2] = [x, y]
    for n, q in D['resize'].items():
        R['parts'][n].update(box=q['box'], size=q['size']); R['parts'][n]['at'][2] = q['z']
    R['parts'].update(D['add']); R['parts']['jetson'].update(screw=55, csk=True)
    h = next(q for q in D['holes'] if q['id'] == 'B')
    assert h['length'][0] <= 55 - D['plates']['middle']['t'] <= h['length'][1]


def holes():
    """One entry per hole: {id, deck, x, y, h (its line in decks.yaml), size}"""
    P = {'jetson': b.JETSON_HOLES, 'stack_base': b.STACK_HOLES, 'isolator_mount': b.im.HOLES, 'lidar': b.LIDAR_HOLES, 'imu': b.IMU_HOLES}; out = []
    for h in D['holes']:
        if h.get('from') == 'posts':
            pts = D['posts']['at']
        else:
            p = b.R['parts']['stack' if h['part'] == 'stack_base' else h['part']]
            # hung upside down by a half turn about the y axis (isolator mount, LiDAR) or the x axis (IMU), the same way build.py draws them
            f = (-1, 1) if p.get('flip') or p['kind'] == 'lidar' else (1, -1) if p['kind'] == 'imu' else (1, 1)
            pts = b.turned([(x * f[0], y * f[1]) for x, y in P[h['part']]], p.get('turn', 0), p['at'])
        pts = sorted(pts, key=lambda q: (-round(q[0]), -q[1]))
        out += [{'id': f"{h['id']}{i + 1}", 'deck': k, 'x': x, 'y': y, 'h': h, 'size': h['screw'].split()[0]} for k in h['deck'] for i, (x, y) in enumerate(pts)]
    return out


def dia(q):
    return SIZE[q['size']][q['h']['thread'] == 'tap']


def deck(name):
    p = b.R['plates'][name]; z = p['top'] - p['t']
    s = b.box((p['x'], p['y'], p['t']), (0, 0, z + p['t'] / 2)).edges('|Z').fillet(6)
    for q in H:
        if q['deck'] == name:
            s = s.cut(b.cyl(dia(q), p['t'] + 2, (q['x'], q['y'], z - 1)))
            if q['h'].get('csk'):
                c = CSK[q['size']]; k = (c - dia(q)) / 2                 # always from the underside here
                s = s.cut(cq.Workplane('XY', origin=(q['x'], q['y'], z)).circle(c / 2).workplane(offset=k).circle(dia(q) / 2).loft())
    return s


def screw(h, t):
    """(what to buy, warning)"""
    k = h['screw'].split()[0]
    if 'length' in h:
        ok = [v for v in LENGTHS[k] if t + h['length'][0] <= v <= t + h['length'][1]]
        return f"{h['screw']} x {' or '.join(map(str, ok))} mm"
    if 'grip' in h:                                                       # longest stock screw that stays flush with the far side
        v = max(v for v in LENGTHS[k] if v <= h['grip'] + t + 1e-6)
        return f"{h['screw']} x {v} mm, no longer"
    return h['screw']


def confirmed(h):
    return h['pattern'] in b.TRUSTED and h['place'] in b.TRUSTED


def blockers(name):
    return [f"{h['id']}, {h['for']}: {'hole pattern' if h['pattern'] not in b.TRUSTED else 'position'} not confirmed" for h in D['holes'] if name in h['deck'] and not confirmed(h)] + \
           [f"{u['id']}, {u['for']}: not measured" for u in D['unknown'] if u['deck'] == name] + ['Cable holes: not placed']


def check(B, S):
    """Problems with the holes or the order. Empty is good."""
    bad = []; t = {n: p['t'] for n, p in D['plates'].items()}
    for n in DECK:
        q = [v for v in H if v['deck'] == n]
        for i, a in enumerate(q):
            edge = E - max(abs(a['x']), abs(a['y'])) - dia(a) / 2
            if edge < 2 * t[n]:
                bad.append(f"{n} {a['id']}: only {edge:.1f} mm of metal to the edge")
            for c in q[i + 1:]:
                g = ((a['x'] - c['x']) ** 2 + (a['y'] - c['y']) ** 2) ** .5 - (dia(a) + dia(c)) / 2
                if g < t[n]:
                    bad.append(f"{n} {a['id']} and {c['id']}: only {g:.1f} mm of metal between them")
    done, seen = {}, set()
    for i, s in enumerate(D['steps'], 1):
        here = done.setdefault(s['module'], [])
        new = [m for m in S if any(m.startswith(p) for p in s['parts']) and not m.startswith('jetson_screw')]
        for p in s['parts']:
            if not any(m.startswith(p) for m in S):
                bad.append(f'step {i}: no part called {p}')
        for hid in s['holes']:
            seen.add(hid); h = next((v for v in D['holes'] if v['id'] == hid), None)
            if not h or h.get('from') == 'posts' and s['module'] != 'Deck 1':
                continue
            for q in [v for v in H if v['h'] is h and (h.get('from') != 'posts' or v['deck'] == 'lower')]:
                pl = b.R['plates'][q['deck']]; up = h['head'] == 'top'; L = 90       # room for a driver, straight out from the screw head
                z = pl['top'] + .5 if up else pl['top'] - pl['t'] - .5 - L
                tool = b.cyl(7, L, (q['x'], q['y'], z))
                for m in here:
                    lo, hi = B[m]
                    if lo[0] < q['x'] + 3.5 and hi[0] > q['x'] - 3.5 and lo[1] < q['y'] + 3.5 and hi[1] > q['y'] - 3.5 and lo[2] < z + L and hi[2] > z:
                        if sum(v.Volume() for v in tool.intersect(S[m][2]).vals()) > 1:
                            bad.append(f"step {i}: {q['id']} is covered by {m}, fitted earlier")
        here += new
    left = {v['id'] for v in D['holes'] + D['unknown']} - seen
    return bad + [f'hole {v} is in no step' for v in sorted(left)]


def covered(B):
    """Jetson screws that end up under another part, so that part must come off first."""
    return {q['id']: [p for p in ('esc', 'buck') if B[p][0][0] - 3 < q['x'] < B[p][1][0] + 3 and B[p][0][1] - 3 < q['y'] < B[p][1][1] + 3] for q in H if q['h']['id'] == 'B'}


def sheet(name, B):
    """One Letter page at full size. Seen from above, front of the robot at the top."""
    W, T = 215.9, 279.4; fig = plt.figure(figsize=(W / 25.4, T / 25.4)); ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, W); ax.set_ylim(0, T); ax.axis('off')
    cx, cy = W / 2, T - 13 - E; X = lambda y: cx - y; Y = lambda x: cy + x; why = blockers(name); pl = D['plates'][name]
    from matplotlib.patches import FancyBboxPatch
    ax.add_patch(FancyBboxPatch((cx - E + 6, cy - E + 6), 2 * E - 12, 2 * E - 12, boxstyle='round,pad=6,rounding_size=6', fc='#f6f7f9', ec='black', lw=1.2))
    U = {u['part']: u for u in D['unknown'] if u['deck'] == name}
    show = {'lower': ['imu'], 'middle': ['jetson', 'stack_base', 'isolator_mount'], 'upper': ['lidar']}[name] + list(U)
    for m in show:
        (x0, y0, z0), (x1, y1, z1) = B[m]; u = U.get(m); under = z1 <= b.R['plates'][name]['top'] - pl['t'] + 1
        ax.add_patch(plt.Rectangle((X(y1), Y(x0)), y1 - y0, x1 - x0, fc='none', ec='#c05a00' if u else '#7c8796', lw=1, ls=(0, (5, 3)) if under else '-', alpha=.9))
        lab = f"{u['id']}  {u['for']}\nmeasure holes" if u else {'imu': 'IMU', 'jetson': 'Jetson', 'stack_base': 'Teensy base', 'isolator_mount': 'Isolator mount', 'lidar': 'LiDAR'}[m]
        at = {'battery_holder': (X(0), Y(-60)), 'esc': (X(-14), Y(44)), 'buck': (X(-3), Y(-80)), 'jetson': (X(62), Y(0)), 'fuse_box': (X(-52), Y((x0 + x1) / 2)), 'imu': (X(0), Y(0)), 'lidar': (X(0), Y(0)), 'isolator_mount': (X((y0 + y1) / 2), Y(x0 + 8))}.get(m, (X((y0 + y1) / 2), Y((x0 + x1) / 2)))
        ax.text(*at, lab, ha='center', va='center', fontsize=7, color='#c05a00' if u else '#5b6675', rotation=90 if m == 'fuse_box' else 0)
    row = []
    for q in [v for v in H if v['deck'] == name]:
        px, py, r = X(q['y']), Y(q['x']), dia(q) / 2; c = '#c62828' if q['h']['thread'] == 'tap' else '#1257a6'
        ax.add_patch(plt.Circle((px, py), r, fc='white', ec=c, lw=1)); [ax.plot(*v, color=c, lw=.5) for v in (([px - r - 2.5, px + r + 2.5], [py, py]), ([px, px], [py - r - 2.5, py + r + 2.5]))]
        if q['h'].get('csk'):
            ax.add_patch(plt.Circle((px, py), CSK[q['size']] / 2, fc='none', ec=c, lw=.8, ls=':'))
        ax.text(px + r + 1, py + r + .8, q['id'], fontsize=7.5, color=c, weight='bold')
        k = SIZE[q['size']]; l, f = E - q['y'], E - q['x']
        row.append([q['id'] + ('' if confirmed(q['h']) else ' *'), f'{l:.1f}  ({l / 25.4:.3f} in)', f'{f:.1f}  ({f / 25.4:.3f} in)', k[3] if q['h']['thread'] == 'tap' else k[2],
                    f"Tap {q['size']}" if q['h']['thread'] == 'tap' else 'Countersink underneath' if q['h'].get('csk') else 'Plain', q['h']['for']])
    ax.text(cx, T - 9, f"{DECK[name].upper()}   FRONT OF ROBOT", ha='center', fontsize=10, weight='bold')
    if why:
        ax.text(cx, cy, 'DRAFT - DO NOT DRILL', ha='center', va='center', fontsize=40, color='#c62828', alpha=.10, rotation=35, weight='bold')
    y = cy - E - 4.5
    ax.text(7, y, 'Seen from above. Blue: plain hole. Red: tapped. Dashed: part is under the deck. Orange: holes still to be measured.   * not confirmed', fontsize=6.2)
    ax.plot([W - 57, W - 7], [y - 4, y - 4], color='k', lw=1.5); [ax.plot([v, v], [y - 5.2, y - 2.8], color='k', lw=1) for v in (W - 57, W - 7)]; ax.text(W - 32, y - 8, 'Must measure exactly 50 mm', ha='center', fontsize=6)
    xs = (7, 19, 48, 77, 108, 135); y -= 5; [ax.text(v, y, s, fontsize=6.2, weight='bold') for v, s in zip(xs, ('Hole', 'From left edge, mm', 'From front edge, mm', 'Drill', 'Then', 'For'))]
    for r in row:
        y -= 3.25; [ax.text(v, y, s, fontsize=6.2) for v, s in zip(xs, r)]
    return fig


def guide(name):
    """Lies on top of the deck and hooks over its front and left edges. Printed with the hooks up, then turned over."""
    t, lip, drop = 6.0, 3.0, 2.5; why = blockers(name)
    s = b.box((2 * E, 2 * E, t), (0, 0, t / 2)).edges('|Z').fillet(4)
    s = s.union(b.box((lip, 2 * E - 30, t + drop), (E + lip / 2, 0, (t + drop) / 2))).union(b.box((2 * E - 30, lip, t + drop), (0, E + lip / 2, (t + drop) / 2)))
    for q in H:
        if q['deck'] == name:
            s = s.cut(b.cyl(GUIDE, t + 2, (q['x'], q['y'], -1))).cut(cq.Workplane('XY', origin=(q['x'], q['y'], 0)).circle(GUIDE / 2 + 1).workplane(offset=1).circle(GUIDE / 2).loft())
    # z = 0 is the face on top in use: front is +x, so text runs along -y and is readable with the front away from you
    txt = cq.Workplane('XY', origin=(0, 0, -.01)).transformed(rotate=(0, 0, -90)).text(f"{DECK[name].upper()}   FRONT UP\n" + ('DRAFT - DO NOT DRILL' if why else 'BIT 5/64 in'), 8, .8)
    s = s.cut(txt.translate((-68 if name != 'lower' else -60, 0, 0)))
    return s.mirror('XZ')                                              # turned over in use, so it must be printed as a mirror image


def tap_guide():
    """Holds a tap upright over a drilled hole. Generic, does not depend on any measurement."""
    w, h = 20.0, 22.0; n = list(TAP_OD); s = cq.Workplane('XY').box(w * len(n), 26, h, centered=(True, True, False)).edges('|Z').fillet(3)
    for i, k in enumerate(n):
        x = (i - (len(n) - 1) / 2) * w
        s = s.cut(b.cyl(TAP_OD[k] + .3, h + 2, (x, 0, -1))).cut(cq.Workplane('XY', origin=(x, 0, 0)).circle(TAP_OD[k] / 2 + 2.2).workplane(offset=2).circle(TAP_OD[k] / 2 + .15).loft())   # room for chips
        s = s.cut(cq.Workplane('XY', origin=(x, -9, h - .8)).text(k, 4.6, 1, halign='center', valign='center'))
    return s


def report(bad, cov):
    L = ['# Drilling and assembly', '', '_Made by `drill.py` from `decks.yaml`. Do not edit this file._', '',
         '**DRAFT. Do not drill yet.** The layout copies the wood robot onto three 3 mm aluminum plates, 8 x 8 in, with 3 in and 6 in standoffs.', '',
         '## Order of work', '', '1. Measure what is missing (next table) and put it in `decks.yaml`.', '2. Print the [full-size sheets](out/drill/drill_sheets.pdf) on paper at 100% and lay the real parts on them.',
         '3. Fix anything that is off, then print the drill guides, see [PRINTING.md](../PRINTING.md).', '4. Spot every hole with a 5/64 in bit through the guide. Take the guide off and open each hole to its final size.', '5. Tap the red holes, holding the tap upright with the printed tap guide.', '6. Countersink, remove burrs, then assemble in the order below.', '',
         '## Still to measure', '', 'No hole can be drilled for these yet. The fourth column is only for cross-checking, never for drilling.', '', '| Mark | Part | Deck | Known or expected | Measure | Plan |', '|---|---|---|---|---|---|']
    L += [f"| {u['id']} | {u['for']} | {DECK[u['deck']][-1]} | {u['have']} | **{u['how']}** | {u['plan']} |" for u in D['unknown']]
    L += ['', '## Hole pattern known, but check first', '', '| Mark | Part | Check |', '|---|---|---|'] + [f"| {c['id']} | {c['for']} | {c['check']} |" for c in D['confirm']]
    L += ['', '## Pick the part first', ''] + [f'- {c}' for c in D['choose']]
    L += ['', D['cables'] + '.', '', '## Holes already worked out', '', '| Mark | For | Deck | Holes | Drill | Then | Screw | Goes in from | Confirmed? | Note |', '|---|---|---|---|---|---|---|---|---|---|']
    for h in D['holes']:
        k = SIZE[h['screw'].split()[0]]; tap = h['thread'] == 'tap'; n = len([q for q in H if q['h'] is h and q['deck'] == h['deck'][0]])
        L.append(f"| {h['id']} | {h['for']} | {', '.join(DECK[d][-1] for d in h['deck'])} | {n}{' each' if len(h['deck']) > 1 else ''} | {k[3] if tap else k[2]} | {'Tap ' + h['screw'].split()[0] if tap else 'Countersink underneath' if h.get('csk') else ''} | "
                 f"{screw(h, D['plates'][h['deck'][0]]['t'])} | {'above' if h['head'] == 'top' else 'below' if h['head'] == 'bottom' else ''} | {'Yes' if confirmed(h) else '**' + ('Position' if h['pattern'] in b.TRUSTED else 'Pattern') + ' not yet**'} | {h['note']} |")
    L += ['', 'Exact hole positions are on the sheets, measured from the left and front edges, seen from above.', '']
    for n in DECK:
        L += [f'![{DECK[n]}](out/drill/{n}.png)', '']
    L += ['## Assembly order', '', 'Build each deck on the bench, then join them from the bottom up. To take the robot apart, go backwards.', '', '| Step | Build | Do this | Holes | Check before going on |', '|---|---|---|---|---|']
    L += [f"| {i} | {s['module']} | {s['do']} | {', '.join(s['holes'])} | {s['check']} |" for i, s in enumerate(D['steps'], 1)]
    nm = {'esc': 'motor controller', 'buck': 'buck converter'}; c = {k: v for k, v in cov.items() if v}
    L += ['', '## What the order means later', '', f"- Jetson screws {', '.join(c)} end up under the {' and '.join(dict.fromkeys(nm[v] for q in c.values() for v in q))}. To remove the Jetson, those come off first." if c else '- All Jetson screws stay reachable.',
          '- The Teensy base screws end up under the Teensy. To move the base, the Teensy comes off first.', '- Deck 3 comes off with its four top screws.', '', '## Automatic checks', '',
          'Metal left at edges and between holes, and that no screw head is covered by a part fitted earlier in the same module. Parts marked in orange are not checked until their holes are known.', ''] + [f'- **{v}**' for v in bad or ['No problems found']]
    (HERE / 'ASSEMBLY.md').write_text('\n'.join(L) + '\n')


def setup():
    global H
    b.R = robot_data.load(HERE / 'as_built.yaml', edit=merge); H = holes(); b.plate = deck


def main():
    setup(); OUT.mkdir(parents=True, exist_ok=True)
    S = b.solids(); hit = b.overlaps(S); M = {n: (b.COLOR[c], b.mesh(v)) for n, (_, c, v) in S.items()}; B = {n: m.bounds for n, (_, m) in M.items()}
    bad = check(B, S); cov = covered(B)
    with PdfPages(OUT / 'drill_sheets.pdf') as pdf:
        for n in DECK:
            f = sheet(n, B); pdf.savefig(f); f.savefig(OUT / f'{n}.png', dpi=150); plt.close(f)
    for f in OUT.glob('*_guide.stl'):
        f.unlink()
    for n in DECK:
        tag = 'DRAFT' if blockers(n) else 'FINAL'
        cq.exporters.export(guide(n), str(OUT / f'{tag}_{n}_guide.stl'), tolerance=.05)
        cq.exporters.exportDXF(deck(n).faces('>Z').wires(), str(OUT / f'{n}_deck.dxf'))
    cq.exporters.export(tap_guide(), str(OUT / 'tap_guide.stl'), tolerance=.05)
    sc = trimesh.Scene()
    for n, (c, t) in M.items():
        t = (t.simplify_quadric_decimation(face_count=12000) if len(t.faces) > 12000 else t.copy()).apply_scale(.001); t.apply_transform([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]])
        t.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(name=n, baseColorFactor=[*c[:3], 255], metallicFactor=.1, roughnessFactor=.7)); sc.add_geometry(t, node_name=n, geom_name=n)
    (OUT / 'decks.glb').write_bytes(sc.export(file_type='glb'))
    report(bad, cov); print(len(S), 'separate parts'); print('touching:', hit or 'none'); print('problems:', *(bad or ['none']), sep='\n  '); print('covered later:', cov)


if __name__ == '__main__':
    main()
