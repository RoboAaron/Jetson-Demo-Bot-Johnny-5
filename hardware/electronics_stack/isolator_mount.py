#!/usr/bin/env python3
"""Upright holder for the two ADuM1201 isolators. Stands at the front edge of deck 2, so the motor controller's short wires reach.

Version 2. The user mounted the first print with the front of its foot past the deck's edge, which left the screw holes over the edge.
Here the screws are back over the wood and outside the isolators, so a driver reaches them with the isolators and plugs in.

One printed part. Prints flat on its back, no supports. The channels are the same as on the printed upper_deck, which fits the real boards.
Motor controller plugs at the bottom, Teensy plugs at the top. All plugs point out of the front.
Coordinates as used: deck is z = 0, the back is y = 0, the plugs point toward +y.
Run: python3 isolator_mount.py <output folder>     (needs cadquery)
"""
import sys
from pathlib import Path
import cadquery as cq
from electronics_stack import box, iso_len, iso_wid, iso_t, iso_lift, rail_len, fit, wood_bore

# ===================== PARAMETERS (mm) =====================
width = 47.0
height = 46.5
plate_t = 4.0
foot_d, foot_t = 31.0, 4.0
iso_cx = (-8.0, 8.0)     # the two boards, side by side
iso_cz = 24.0            # middle of the boards. Leaves 8 mm under the lower plugs for wires
rail_t = 1.2
tie_w, tie_h = 1.8, 4.4  # zip tie slots, for ties up to 2.5 mm wide (the slot is long so the tie can sit on the chip)
tie_recess = 1.3         # tie is sunk into the back, so the back can sit against something flat
screw_x, screw_y = 17.4, 12.0    # wood screws, between the isolators and the side ribs
head_d = 7.6             # shallow cone: a #6 flat head sits flush, a pan head sits on its rim
driver_d = 6.0           # shaft of a #2 Phillips screwdriver
deck_edge = 23.5         # the deck's front edge in the photos, 20 to 24 mm from the back of the mount
gusset_t, gusset = 2.4, 22.0
header_h, plug_h = 7.0, 16.0     # JST-XH socket, and socket with plug, above the board
# ===========================================================


def ycyl(x, z, y0, y1, d):
    return cq.Workplane('XZ', origin=(0, y0, 0)).center(x, z).circle(d / 2).extrude(-(y1 - y0))


def mount():
    m = box(-width / 2, width / 2, 0, plate_t, 0, height).edges('|Y and >Z').fillet(3)
    m = m.union(box(-width / 2, width / 2, 0, foot_d, 0, foot_t).edges('|Z and >Y').fillet(3))
    for s in (1, -1):
        x = s * (width / 2 - gusset_t / 2)
        tri = cq.Workplane('YZ', origin=(x - gusset_t / 2, 0, 0)).polyline([(plate_t - 1, foot_t - 1), (plate_t + gusset, foot_t - 1), (plate_t + gusset, foot_t), (plate_t, foot_t + gusset), (plate_t - 1, foot_t + gusset)]).close()
        m = m.union(tri.extrude(gusset_t))
    w = iso_wid / 2 + fit / 2; z0, z1 = iso_cz - rail_len / 2, iso_cz + rail_len / 2
    for x in iso_cx:
        for s in (1, -1):
            m = m.union(box(x + s * (w - 1.2), x + s * (w + rail_t), plate_t - .5, plate_t + iso_lift, z0, z1))
            m = m.union(box(x + s * w, x + s * (w + rail_t), plate_t - .5, plate_t + iso_lift + iso_t + 1.4, z0, z1))
            m = m.cut(box(x + s * (w + rail_t), x + s * (w + rail_t + tie_w), -1, plate_t + 1, iso_cz - tie_h / 2, iso_cz + tie_h / 2))
            # wire tie points: Teensy wires at the top, motor controller wires on the foot
            m = m.cut(box(x + s * 2, x + s * 4, -1, plate_t + 1, 37.2, 40.2))
        m = m.cut(box(x - w - rail_t - .5, x + w + rail_t + .5, -1, tie_recess, iso_cz - tie_h / 2, iso_cz + tie_h / 2))
        m = m.cut(box(x - 3, x + 3, -1, tie_recess, 37.2, 40.2))
    for c in (-6, 6):
        for s in (1, -1):
            m = m.cut(box(c + s * 2, c + s * 4, 25, 28, -1, foot_t + 1))
        m = m.cut(box(c - 3, c + 3, 25, 28, -1, 1.5))
    k = (head_d - wood_bore) / 2
    for x in (-screw_x, screw_x):
        m = m.cut(cq.Workplane('XY', origin=(x, screw_y, -1)).circle(wood_bore / 2).extrude(foot_t + 2))
        m = m.cut(cq.Workplane('XY', origin=(x, screw_y, foot_t - k)).circle(wood_bore / 2).workplane(offset=k).circle(head_d / 2).loft())
    for x, z, txt, size in ((0, 43.4, 'TEENSY', 4), (0, 7.5, 'MOTOR CTRL', 4)):
        m = m.cut(cq.Workplane('XZ', origin=(x, plate_t - .6, z)).text(txt, size, -2, kind='bold', halign='center', valign='center').mirror('YZ', (x, 0, 0)))
    return m


def boards(plugs=True):
    """Stand-ins for the isolators, with or without their plugs."""
    out = {}; h = plug_h if plugs else header_h; y = plate_t + iso_lift
    for i, x in enumerate(iso_cx):
        g = box(x - iso_wid / 2, x + iso_wid / 2, y, y + iso_t, iso_cz - iso_len / 2, iso_cz + iso_len / 2)
        for s in (1, -1):
            c = iso_cz + s * (iso_len / 2 - 1.8)
            g = g.union(box(x - 6.2, x + 6.2, y + iso_t, y + iso_t + h, c - 2.9, c + 2.9)).union(box(x - 4.5, x + 4.5, y - 2.5, y, c - 1, c + 1))
        out[f'isolator_{i + 1}'] = g.union(box(x - 2, x + 2, y + iso_t, y + iso_t + 1.75, iso_cz - 2.5, iso_cz + 2.5))
    return out


def drivers():
    """Room for a screw head and the screwdriver, with the boards and plugs in."""
    return {f'driver_{i}': cq.Workplane('XY', origin=(x, screw_y, foot_t + .01)).circle(3.6).extrude(3).faces('>Z').workplane().circle(driver_d / 2).extrude(80) for i, x in enumerate((-screw_x, screw_x))}


HOLES = [(-screw_x, screw_y), (screw_x, screw_y)]

if __name__ == '__main__':
    out = Path(sys.argv[1] if len(sys.argv) > 1 else '.'); out.mkdir(parents=True, exist_ok=True)
    m = mount(); v = lambda a, b: a.intersect(b).val().Volume() if a.intersect(b).solids().size() else 0
    bad = [n for n, b in {**boards(), **drivers()}.items() if v(m, b) > .01] + [f'{a}/{b}' for a, p in boards().items() for b, q in drivers().items() if v(p, q) > .01]
    print('clashes:', bad or 'none')
    p = m.rotate((0, 0, 0), (1, 0, 0), 90); b = p.val().BoundingBox(); p = p.translate((0, 0, -b.zmin))      # on its back for printing
    cq.exporters.export(p, str(out / 'isolator_mount.stl'), tolerance=.05); cq.exporters.export(p, str(out / 'isolator_mount.step'))
    print(f'isolator_mount: {b.xlen:.1f} x {b.ylen:.1f} x {b.zlen:.1f} mm, {m.val().Volume() / 1000 * 1.27:.0f} g solid PETG, pieces {m.solids().size()}, valid {m.val().isValid()}')
    sys.exit(bool(bad))
