#!/usr/bin/env python3
"""Builds the robot as it stands today from as_built.yaml: out/as_built.glb, out/as_built.png, out/as_built_spacing.png and AS_BUILT.md.

  python3 as_built.py           python3 as_built.py step   also out/as_built.step (not in git)
"""
import sys
from pathlib import Path
import cadquery as cq
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import trimesh
import build as b
import robot_data

HERE = Path(__file__).resolve().parent
R = b.R = robot_data.load(HERE / 'as_built.yaml')
IN = 25.4
LOOK = {'jetson': '#8d93a1', 'stack_base': '#5a9e6f', 'usb_a_plugs': '#e07b20', 'switch': '#c9b458', 'bus_bar': '#c0504d', 'fuse_box': '#d08a3c', 'esc': '#7a8fd0', 'buck': '#9a7fb8',
        'battery_holder': '#f08040', 'isolator_mount': '#35b0a0', 'mast': '#555', 'mast_foot': '#777', 'button': '#aaa', 'clamp_left': '#bbb', 'clamp_right': '#bbb'}
NAME = {'jetson': 'Jetson', 'stack_base': 'Teensy stack', 'usb_a_plugs': 'USB', 'switch': 'Anti-spark\nswitch', 'bus_bar': 'Bus bar', 'fuse_box': 'Fuse box', 'esc': 'Motor\ncontroller', 'buck': 'Buck\nconverter',
        'battery_holder': 'Batteries', 'isolator_mount': 'Isolators\n(proposed)', 'mast_foot': 'Mast', 'button': 'Button', 'clamp_left': 'Axle\nclamp', 'clamp_right': 'Axle\nclamp'}


def spacing(B):
    """[(what, mm, note)] worked out from the model."""
    P = R['plates']; J, T, F, W, S = B['jetson'], B['stack_base'], B['fuse_box'], B['bus_bar'], B['switch']; e = 101.6
    return [('Clear gap, deck 1 to deck 2', P['middle']['top'] - 12 - P['lower']['top'], 'A 3 in standoff'),
            ('Clear gap, deck 2 to top deck', P['upper']['top'] - 12 - P['middle']['top'], 'A 6 in standoff'),
            ('Above the batteries, to the underside of deck 2', P['middle']['top'] - 12 - B['battery_holder'][1][2], 'Motor controller, buck converter and wires share this'),
            ('Above the Jetson, to the top deck', P['upper']['top'] - 12 - J[1][2], 'The LiDAR hangs down 35 mm into this'),
            ('Jetson to the rear edge', J[0][0] + e, 'Room for its power and network plugs'),
            ('Jetson to the left edge', e - J[1][1], 'Almost flush'),
            ('Jetson to the Teensy stack', T[0][0] - J[1][0], 'Too small for a USB-A plug behind the stack'),
            ('Left end of the Teensy stack to the left edge', e - T[1][1], 'The USB-A plug passes here'),
            ('Jetson to the right edge', J[0][1] + e, 'The switch, bus bar and fuse box fill this strip'),
            ('Anti-spark switch to the bus bar', W[0][0] - S[1][0], 'Full of cable'),
            ('Bus bar to the fuse box', F[0][0] - W[1][0], 'Full of cable'),
            ('Isolators to the motor controller', B['esc'][0][1] - B['isolator_1'][1][1], 'Plugs and wire bends go here, in the proposed place'),
            ('Motor controller to the buck converter', B['esc'][0][0] - B['buck'][1][0], 'Least certain')]


def drawing(B):
    fig, axs = plt.subplots(1, 3, figsize=(19, 7.6), gridspec_kw={'width_ratios': [1.15, 1.05, 1.05]}); e = 101.6; P = R['plates']
    def rect(ax, x, y, w, h, **k): ax.add_patch(plt.Rectangle((x, y), w, h, **{'ec': '#333', 'lw': 1, **k}))
    def dim(ax, p, q, t, off=(4, 0), **k):
        ax.annotate('', p, q, arrowprops=dict(arrowstyle='<->', shrinkA=0, shrinkB=0, color='#b00020', lw=1.4)); ax.text((p[0] + q[0]) / 2 + off[0], (p[1] + q[1]) / 2 + off[1], t, color='#b00020', fontsize=11, va='center', **k)
    a = axs[0]                                                                            # from the left side, front to the left
    for x, _ in {(h[0], 0) for h in R['holes'][0]['at']}:
        rect(a, -x - 3.2, P['lower']['top'] - 24, 6.4, P['upper']['top'] - P['lower']['top'] + 64, fc='#c9ccd2')
    for p in P.values():
        rect(a, -e, p['top'] - p['t'], 2 * e, p['t'], fc='#d6b278')
    for n in ('battery_holder', 'esc', 'buck', 'isolator_mount', 'fuse_box', 'bus_bar', 'switch', 'jetson', 'stack_base', 'mast_foot', 'button'):
        (x0, _, z0), (x1, _, z1) = B[n]; rect(a, -x1, z0, x1 - x0, z1 - z0, fc=LOOK[n], alpha=.45 if n in ('isolator_mount', 'fuse_box', 'bus_bar', 'switch') else .9)
        if n not in ('fuse_box', 'bus_bar', 'switch', 'isolator_mount'):
            a.text(-(x0 + x1) / 2, (z0 + z1) / 2, NAME[n].replace('\n', ' ' if n != 'esc' else '\n'), ha='center', va='center', fontsize=9)
    for p, q in (('lower', 'middle'), ('middle', 'upper')):
        g = P[q]['top'] - 12 - P[p]['top']; dim(a, (e + 9, P[p]['top']), (e + 9, P[q]['top'] - 12), f'{g:.0f} mm\n{g / IN:.1f} in')
    g = P['upper']['top'] - 12 - B['jetson'][1][2]; dim(a, (20, B['jetson'][1][2]), (20, P['upper']['top'] - 12), f'{g:.0f} mm above\nthe Jetson')
    a.text(-e, P['upper']['top'] + 44, 'FRONT', weight='bold'); a.set_title('From the left side'); a.set_xlim(-e - 8, e + 50); a.set_ylim(-40, 300)
    for ax, title, below in ((axs[1], 'Deck 2 from above', False), (axs[2], 'Below deck 2, seen from above', True)):
        rect(ax, -e, -e, 2 * e, 2 * e, fc='#f4ead6', lw=2)
        for n in (('battery_holder', 'clamp_left', 'clamp_right', 'buck', 'esc', 'isolator_mount') if below else ('jetson', 'stack_base', 'usb_a_plugs', 'switch', 'bus_bar', 'fuse_box')):
            (x0, y0, _), (x1, y1, _) = B[n]; rect(ax, -y1, x0, y1 - y0, x1 - x0, fc=LOOK[n], alpha=.25 if n == 'battery_holder' else .85)
            if n == 'battery_holder':
                ax.text(-y1 + 2, x0 + 3, 'Batteries below', fontsize=9, color='#a04000')
            elif n == 'isolator_mount':
                ax.text(-(y0 + y1) / 2, x0 - 2, NAME[n], ha='center', va='top', fontsize=9)
            else:
                ax.text(-(y0 + y1) / 2, (x0 + x1) / 2, NAME[n], ha='center', va='center', fontsize=9)
        if below:
            for n in ('isolator_1', 'isolator_2'):
                (x0, y0, _), (x1, y1, _) = B[n]; rect(ax, -y1, x0, y1 - y0, x1 - x0, fc='#f4f4ef')
        for x, y in R['holes'][0]['at']:
            ax.add_patch(plt.Circle((-y, x), 6.3, fc='#bbb', ec='#333'))
        q = [h for h in b.holes_for('middle') if h[3] == 'Jetson']
        for x, y, *_ in q:
            ax.add_patch(plt.Circle((-y, x), 2.5, fc='white' if not below else '#b00020', ec='#333'))
        if below:
            ax.text(0, -e - 9, 'Red dots: heads of the four Jetson screws', ha='center', color='#b00020', fontsize=10)
        ax.text(0, e + 5, 'FRONT', ha='center', weight='bold'); ax.set_title(title, pad=16); ax.set_xlim(-e - 8, e + 8); ax.set_ylim(-e - 16, e + 14)
    a = axs[1]; J, T = B['jetson'], B['stack_base']
    dim(a, (-60, -e), (-60, J[0][0]), f'{J[0][0] + e:.0f} mm'); dim(a, (-e, 75), (-T[1][1], 75), f'{e - T[1][1]:.0f} mm', (0, 7), ha='center')
    dim(a, (-J[0][1], -90), (e, -90), f'{J[0][1] + e:.0f} mm', (0, 6), ha='center')
    for a in axs:
        a.set_aspect('equal'); a.axis('off')
    fig.suptitle('Johnny-5 as it stands today, read from photos. Decks good to about 3 mm, parts to about 5 mm', fontsize=14)
    fig.savefig(b.OUT / 'as_built_spacing.png', dpi=110, bbox_inches='tight'); plt.close(fig)


def report(rows, bad):
    L = ['# The robot as it stands today', '', '_Made by `as_built.py` from `as_built.yaml`. Do not edit this file._', '', '![Spacing](out/as_built_spacing.png)', '', '![Model](out/as_built.png)', '',
         'Read from nine photos by solving the camera positions against a steel ruler. **Decks are good to about 3 mm and parts to about 5 mm**, so this is for planning, not for drilling.', '',
         '## Spacing', '', '| Where | Space | Note |', '|---|---|---|'] + [f'| {a} | {v:.0f} mm ({v / IN:.1f} in) | {n} |' for a, v, n in rows]
    L += ['', '## Parts', '', 'x is forward and y is left of the middle of the decks.', '', '| Part | Middle at x, y | Size from | Place from | Note |', '|---|---|---|---|---|']
    L += [f"| {p['name']} | {p['at'][0]:g}, {p['at'][1]:g} | {p['size']} | {p['place']} | {p.get('note', '')} |" for p in R['parts'].values()]
    L += ['', '## Parts that touch in the model', ''] + [f'- `{x}` and `{y}`' for x, y, _ in bad or [('none', 'none', 0)]]
    (HERE / 'AS_BUILT.md').write_text('\n'.join(L) + '\n')


def main():
    s = b.solids(); bad = b.overlaps(s); m = {n: (b.COLOR[c], b.mesh(v)) for n, (_, c, v) in s.items()}; B = {n: t.bounds for n, (_, t) in m.items()}
    sc = trimesh.Scene()
    for n, (c, t) in m.items():
        t = (t.simplify_quadric_decimation(face_count=12000) if len(t.faces) > 12000 else t.copy()).apply_scale(.001)
        t.apply_transform([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]])
        t.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(name=n, baseColorFactor=[*c[:3], 255], metallicFactor=.1, roughnessFactor=.7)); sc.add_geometry(t, node_name=n, geom_name=n)
    (b.OUT / 'as_built.glb').write_bytes(sc.export(file_type='glb'))
    if 'step' in sys.argv:
        a = cq.Assembly(name='johnny5_as_built')
        for n, (_, c, v) in s.items():
            a.add(v, name=n, color=cq.Color(*[k / 255 for k in b.COLOR[c][:3]]))
        a.export(str(b.OUT / 'as_built.step'))
    b.picture(m, title='Johnny-5 as it stands today, from photos', name='as_built.png')
    rows = spacing(B); drawing(B); report(rows, bad)
    print(len(s), 'separate parts'); print('touching:', bad or 'none'); [print(f'{v:6.1f} mm  {a}') for a, v, _ in rows]


if __name__ == '__main__':
    main()
