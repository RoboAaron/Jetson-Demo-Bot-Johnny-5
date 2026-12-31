#!/usr/bin/env python3
"""Draws current_wiring_diagram.svg and .png. When a wire changes, edit this file and run it again.
Needs: pip install matplotlib
Solid = fitted and checked. Dashed = planned or not checked. Red = open safety gap.
"""
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

AS_OF = '2026-12-31'
INK, POWER, GND, TX, RX, OK, PLAN, GAP = '#1b2430', '#c62828', '#222222', '#00796b', '#e07b00', '#ffffff', '#fff6d6', '#fde0e0'
plt.rcParams.update({'font.family': 'DejaVu Sans', 'svg.fonttype': 'none'})    # keep text as text, so changes show in git
fig, ax = plt.subplots(figsize=(20, 12.4)); ax.set(xlim=(0, 200), ylim=(0, 124)); ax.axis('off')
fig.subplots_adjust(0, 0, 1, 1)


def box(x, y, w, h, title, lines=(), kind=OK):
    dash = '--' if kind == PLAN else '-'
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0,rounding_size=1', fc=kind, ec='#b71c1c' if kind == GAP else INK, lw=1.8, ls=dash))
    n = len(lines); top = y + h / 2 + n * 1.35
    ax.text(x + w / 2, top, title, ha='center', va='center', size=13, weight='bold', color=INK)
    for i, t in enumerate(lines):
        ax.text(x + w / 2, top - 3 - i * 2.7, t, ha='center', va='center', size=10.5, color=INK)


def wire(pts, color=INK, label='', at=None, plan=False, arrow=None, lw=2.4):
    """arrow: 'end', 'start' or None. at: label position."""
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=color, lw=lw, ls=(0, (4, 3)) if plan else '-', solid_capstyle='round', zorder=1)
    if arrow:
        a, b = (pts[-2], pts[-1]) if arrow == 'end' else (pts[1], pts[0])
        ax.annotate('', b, a, arrowprops=dict(arrowstyle='-|>', color=color, lw=lw), zorder=1)
    if label:
        x, y = at or ((xs[0] + xs[-1]) / 2, (ys[0] + ys[-1]) / 2 + 1.2)
        ax.text(x, y, label, ha='center', va='center', size=9.5, color=color, bbox=dict(fc='white', ec='none', pad=.8), zorder=3)


ax.text(4, 119.5, 'Johnny-5 wiring', size=24, weight='bold', color=INK, va='center')
ax.text(4, 115, f'As of {AS_OF}, from the test notes and firmware. Battery-side wiring was last checked on Dec 26.', size=12, color='#4b5563', va='center')
for x, kind, t in ((104, OK, 'Fitted'), (130, PLAN, 'Planned or not checked'), (166, GAP, 'Open safety gap')):
    ax.add_patch(FancyBboxPatch((x, 115.5), 5, 4, boxstyle='round,pad=0,rounding_size=.6', fc=kind, ec=INK, lw=1.4, ls='--' if kind == PLAN else '-'))
    ax.text(x + 7, 117.5, t, size=12, va='center', color=INK)

# ---- Battery side
ax.add_patch(FancyBboxPatch((2, 68), 196, 43, boxstyle='round,pad=0,rounding_size=1', fc='#eef4ff', ec='#9db8e8', lw=1.5, zorder=0))
ax.text(4, 108.5, 'Battery side: 30-42 V', size=13, weight='bold', color='#274b8f', va='center')
box(5, 75, 24, 17, '2x HRB 5S LiPo', ['5000 mAh, in series', '10S, 42 V full'])
box(38, 81, 25, 12, 'XT90-S + switch', ['Nilight 90015A'])
box(72, 73, 16, 21, 'Bus bars', ['RECOIL', '150 A'])
box(97, 82, 15, 9, 'Fuse 60 A')
box(121, 73, 33, 21, 'Flipsky Dual Mini', ['FSESC6.7', 'Firmware 5.02', 'Command timeout 100 ms'])
box(170, 85, 25, 9, 'Left hub motor'); box(170, 73, 25, 9, 'Right hub motor')
box(26, 98, 24, 7, 'No main fuse', kind=GAP); wire([(34, 98), (34, 88.5)], '#b71c1c', arrow='end')
box(97, 98, 15, 8, 'Fuse 10 A', kind=PLAN); box(121, 98, 33, 8, 'Buck to 19 V, 10 A', kind=PLAN); box(170, 98, 25, 8, 'Jetson AGX Orin', kind=PLAN)
wire([(29, 87), (38, 87)], POWER); wire([(63, 87), (72, 87)], POWER); wire([(88, 87), (97, 87)], POWER); wire([(112, 87), (121, 87)], POWER)
wire([(29, 78), (72, 78)], GND, 'Battery minus'); wire([(88, 77), (121, 77)], GND, 'Minus')
wire([(80, 94), (80, 102), (97, 102)], POWER, plan=True); wire([(112, 102), (121, 102)], POWER, plan=True); wire([(154, 102), (170, 102)], POWER, plan=True)
for y0, s in ((89, 'Hall and'), (77, 'Hall and')):
    wire([(154, y0), (170, y0)], '#7a4b00', '3 phase + Hall', (162, y0 + 1.9))

# ---- Isolators: the only link between the two sides
ax.add_patch(FancyBboxPatch((2, 43), 196, 23, boxstyle='round,pad=0,rounding_size=1', fc='#f4f4f6', ec='#c5c8d0', lw=1.5, zorder=0))
ax.text(4, 63.5, 'Isolators (fitted Dec 28): the only link between the two sides', size=13, weight='bold', color='#4b5563', va='center')
ax.text(4, 58.6, 'No ground wire between Teensy and motor controller. Checked open circuit.', size=10.5, color=INK, va='center')
ax.text(4, 55.7, '5 V pin on both controller plugs stays disconnected.', size=10.5, color=INK, va='center')
ax.text(4, 52.8, 'Still to confirm: battery on, Teensy off, its 3.3 V pin should read near 0 V.', size=10.5, color='#8a5a00', va='center')
for x0, side, r, t in ((90, 'Left', 0, 1), (146, 'Right', 7, 8)):
    box(x0, 49, 46, 9, f'ADuM1201, {side.lower()} motor')
    xc = 124 if side == 'Left' else 148.5
    for dx, c, top, bot, a in ((4, POWER, '3.3 V', '3.3 V', None), (16, TX, 'TX', f'Pin {r}', 'end'), (28, RX, 'RX', f'Pin {t}', 'start'), (40, GND, 'GND', 'GND', None)):
        x = x0 + dx + 1; k = 122.5 + (x0 == 146) * 16 + (dx / 40) * 13.5
        lane = 60.5 + dx / 12 * 1.4 if side == 'Left' else 64.7 - dx / 12 * 1.4
        wire([(k, 73), (k, lane), (x, lane), (x, 58)], c, arrow=a)
        wire([(x, 49), (x, 34)], c, arrow=a)
        ax.text(k, 74.3, top, ha='center', size=8, color=c); ax.text(x + .8, 46.4, bot, size=9.5, color=c, va='center')

# ---- Teensy side
ax.add_patch(FancyBboxPatch((2, 2), 196, 39, boxstyle='round,pad=0,rounding_size=1', fc='#effaf2', ec='#9fd3ae', lw=1.5, zorder=0))
ax.text(4, 38.5, 'Teensy side: 3.3 V and USB', size=13, weight='bold', color='#1f6b3a', va='center')
box(5, 21, 26, 11, 'Laptop', ['Powers the Teensy'])
box(88, 8, 107, 26, 'Teensy 4.1 on Treedix breakout', ['Pin 16 screw terminal is broken, not used'])
wire([(31, 28), (88, 28)], '#1565c0', 'USB: 5 V, data, ground. No USB isolator', (59, 28))
box(40, 6, 24, 19, 'BNO085 IMU', ['Adafruit, 0x4A', 'Upside down', '400 kHz I2C'])
for i, (t, c, a) in enumerate((('3.3 V', POWER, None), ('Pin 20  INT, 10k to 3.3 V', '#6a1b9a', 'start'), ('Pin 18  SDA', TX, None), ('Pin 19  SCL', TX, None), ('Pin 17  RST', '#455a64', 'end'), ('GND', GND, None))):
    y = 23.6 - i * 3.1
    wire([(88, y), (64, y)], c, t, (76, y), arrow=('end' if a == 'end' else 'start' if a else None), lw=1.8)
box(5, 6, 26, 11, 'ESP32 and buzzer', ['Not wired yet'], PLAN)
ax.text(141.5, 13.2, 'Planned, code written but not wired:', ha='center', size=10.5, weight='bold', color='#8a5a00')
ax.text(141.5, 10.5, 'ESP32 GPIO 17 to pin 28,  GPIO 16 from pin 29,  shared GND,  1k in each signal wire.  Buzzer module on pin 30.', ha='center', size=9.5, color='#8a5a00')

here = Path(__file__).resolve().parent
fig.savefig(here / 'current_wiring_diagram.svg', metadata={'Date': None}); fig.savefig(here / 'current_wiring_diagram.png', dpi=130)
