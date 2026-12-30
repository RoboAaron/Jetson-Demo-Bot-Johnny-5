#!/usr/bin/env python3
"""Three-level electronics stack for Johnny-5: Teensy (bottom), two ADuM1201 isolators, ESP32 (top).

Bolts over the end tabs of the existing Teensy breakout mount, so the Teensy stays wired. Printed parts:
  end_frame (print 2), isolator_deck, esp32_deck. All print flat without supports.
Coordinates: chassis surface is z = 0, Teensy mount centred on x = y = 0, long side along x.
Run: python3 electronics_stack.py <output folder>     (needs cadquery)
"""
import sys
from pathlib import Path
import cadquery as cq

# ===================== PARAMETERS (mm) =====================
# Existing Teensy mount (teensy_breakout_mount.py, April 2026)
mount_len, mount_wid = 93.9, 40.54
tab_top = 4.0
tab_inner_x = 32.95                      # Teensy board ends here
tab_hole_x, tab_hole_y = 39.95, 13.0     # M3 holes already in the mount and the chassis

# Heights
level2_z = 45.0          # underside of the isolator deck above the chassis. CHECK: tallest Teensy wiring must fit under it
level_gap = 25.0         # clear height above the isolator deck
deck_t = 3.0

# Frame
foot_t = 4.0
col = 10.0               # square column
frame_out_x = 58.0       # outer face
col_y = 15.25
m3_bore, m3_nut_af, m3_nut_t = 3.4, 5.8, 2.8   # nut slot with clearance
nut_z = 36.8             # M3 x 40 from the top deck ends at 36

# Isolators: 21 x 10 mm, no holes, JST-XH plugs soldered at both ends
iso_len, iso_wid, iso_t = 21.0, 10.0, 1.6
iso_x = (-20.0, 20.0)
iso_lift = 5.0           # room for solder joints underneath
rail_len = 10.0          # the XH bodies are wider than the board, so grip only the middle
# ESP32: SparkFun WRL-20168, from SparkFun's board file. Holes only at the USB end
esp_len, esp_wid, esp_t = 59.69, 22.86, 1.6
esp_hole_in = 2.54
esp_usb_x = -42.0        # x of the USB end. The antenna end stays about 30 mm from the nearest screw
esp_lift = 8.0           # raise to about 14 if header pins point down
m25_bore, m25_nut_af, m25_nut_t = 2.8, 5.3, 2.2

fit = 0.3
# ===========================================================


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cyl(x, y, z0, z1, d):
    return cq.Workplane('XY').workplane(offset=z0).center(x, y).circle(d / 2).extrude(z1 - z0)


def hexagon(x, y, z0, z1, af):
    return cq.Workplane('XY').workplane(offset=z0).center(x, y).polygon(6, af / .8660254).extrude(z1 - z0)


half_w = mount_wid / 2
col_x = frame_out_x - col / 2
level3_z = level2_z + deck_t + level_gap


def end_frame():
    """The +x end; the -x end is the same part turned round. Prints lying on its outer face."""
    f = box(mount_len / 2 + fit, frame_out_x, -half_w, half_w, 0, tab_top + foot_t)
    f = f.union(box(tab_inner_x + .6, frame_out_x, -half_w, half_w, tab_top, tab_top + foot_t))
    for s in (1, -1):
        f = f.union(box(col_x - col / 2, frame_out_x, s * col_y - col / 2, s * col_y + col / 2, 0, level2_z))
    f = f.union(box(frame_out_x - 6, frame_out_x, -col_y, col_y, level2_z - 6, level2_z))
    for s in (1, -1):
        f = f.cut(cyl(tab_hole_x, s * tab_hole_y, 0, 20, m3_bore))
        f = f.cut(cyl(col_x, s * col_y, nut_z - 6, level2_z + 1, m3_bore))
        f = f.cut(box(col_x - m3_nut_af / 2, frame_out_x + 1, s * col_y - m3_nut_af / 2, s * col_y + m3_nut_af / 2, nut_z, nut_z + m3_nut_t))
    return f


def deck(z):
    d = box(-frame_out_x, frame_out_x, -half_w, half_w, z, z + deck_t).edges('|Z').fillet(3)
    return d


def corner_holes(p):
    for sx in (1, -1):
        for sy in (1, -1):
            p = p.cut(cyl(sx * col_x, sy * col_y, 0, 200, m3_bore))
    return p


def tie_slots(p, pts):  # pairs of slots for small zip ties, to hold wires
    for x, y in pts:
        for dx in (-3.5, 3.5):
            p = p.cut(box(x + dx - 1, x + dx + 1, y - 2, y + 2, 0, 200))
    return p


def isolator_deck():
    z = level2_z; top = z + deck_t
    p = deck(z)
    for sx in (1, -1):
        for sy in (1, -1):
            p = p.union(cyl(sx * col_x, sy * col_y, z, level3_z, col - .5))
    for x in iso_x:  # board lies along y: Teensy plug at -y, motor controller plug at +y
        for s in (1, -1):
            w = iso_wid / 2 + fit / 2
            a, b = sorted((x + s * (w - 1.2), x + s * (w + 2.0)))
            p = p.union(box(a, b, -rail_len / 2, rail_len / 2, top, top + iso_lift))
            a, b = sorted((x + s * w, x + s * (w + 2.0)))
            p = p.union(box(a, b, -rail_len / 2, rail_len / 2, top, top + iso_lift + iso_t + 1.4))
            # zip tie down through the deck on each side, over the chip
            a, b = sorted((x + s * (w + 2.4), x + s * (w + 4.4)))
            p = p.cut(box(a, b, -2, 2, 0, 200))
    p = p.cut(box(-7, 7, -13, 13, 0, 200))   # opening for wires between levels
    p = tie_slots(p, [(sx * 38, sy * 16) for sx in (1, -1) for sy in (1, -1)])
    return corner_holes(p)


def esp32_deck():
    z = level3_z; top = z + deck_t; y0 = esp_wid / 2
    p = deck(z)
    hx = esp_usb_x + esp_hole_in; hy = y0 - esp_hole_in
    for s in (1, -1):
        p = p.union(cyl(hx, s * hy, z, top + esp_lift, 6))
        p = p.cut(cyl(hx, s * hy, 0, 200, m25_bore)).cut(hexagon(hx, s * hy, z - 1, z + m25_nut_t, m25_nut_af))
    xe = esp_usb_x + esp_len; b = top + esp_lift
    for s in (1, -1):  # antenna end: slides under two small lips
        def yy(a, c): return sorted((s * a, s * c))
        a, c = yy(y0 - 3, y0 + fit + 2); p = p.union(box(xe - 4, xe + fit + 2, a, c, z, b))
        c1 = b + esp_t + fit
        a, c = yy(y0 + fit, y0 + fit + 2); p = p.union(box(xe - 4, xe + fit + 2, a, c, z, c1 + 1.6))
        a, c = yy(y0 - 3, y0 + fit + 2); p = p.union(box(xe + fit, xe + fit + 2, a, c, z, c1 + 1.6))
        a, c = yy(y0 - 1.0, y0 + fit + 2); p = p.union(box(xe - 4, xe + fit + 2, a, c, c1, c1 + 1.6))
    p = p.cut(box(-30, 8, -6, 6, 0, 200))
    p = tie_slots(p, [(sx * 38, sy * 16) for sx in (1, -1) for sy in (1, -1)] + [(-10, 16), (-10, -16)])
    return corner_holes(p)


def boards():
    """Stand-ins for the real boards, for the fit check and the picture."""
    out = {}
    out['teensy_board'] = box(-32.95, 32.95, -half_w, half_w, 12, 13.54)
    out['teensy_tall'] = box(-31, 31, -half_w, half_w, 13.54, 33)
    for i, x in enumerate(iso_x):
        z = level2_z + deck_t + iso_lift
        g = box(x - iso_wid / 2, x + iso_wid / 2, -iso_len / 2, iso_len / 2, z, z + iso_t)
        for s in (1, -1):  # XH 4-pin header 12.4 x 5.75, plug and wires above, solder below
            c = s * (iso_len / 2 - 1.3 - .5)
            g = g.union(box(x - 6.2, x + 6.2, c - 2.9, c + 2.9, z + iso_t, z + iso_t + 16)).union(box(x - 4.5, x + 4.5, c - 1, c + 1, z - 2.5, z))
        out[f'isolator_{i + 1}'] = g.union(box(x - 2, x + 2, -2.5, 2.5, z + iso_t, z + iso_t + 1.75))
    z = level3_z + deck_t + esp_lift; xb = esp_usb_x; y0 = esp_wid / 2
    e = box(xb, xb + esp_len, -y0, y0, z, z + esp_t).edges('|Z').fillet(2.54)
    e = e.union(box(xb + 34, xb + 58.5, -9, 9, z + esp_t, z + esp_t + 3.2)).union(box(xb - 1, xb + 7, -4.5, 4.5, z + esp_t, z + esp_t + 3.2))
    e = e.union(box(xb + 4, xb + 19, -6, 6, z - 1.6, z))   # microSD socket underneath
    for s in (1, -1): e = e.cut(cyl(xb + esp_hole_in, s * (y0 - esp_hole_in), 0, 200, 3.048))
    out['esp32'] = e
    return out


def parts():
    f = end_frame()
    return {'end_frame': f, 'end_frame_2': f.rotate((0, 0, 0), (0, 0, 1), 180), 'isolator_deck': isolator_deck(), 'esp32_deck': esp32_deck()}


if __name__ == '__main__':
    out = Path(sys.argv[1] if len(sys.argv) > 1 else '.'); out.mkdir(parents=True, exist_ok=True)
    p = parts()
    flat = {'end_frame': p['end_frame'].rotate((0, 0, 0), (0, 1, 0), 90), 'isolator_deck': p['isolator_deck'], 'esp32_deck': p['esp32_deck']}
    for n, s in flat.items():
        b = s.val().BoundingBox(); s = s.translate((-b.center.x, -b.center.y, -b.zmin))
        cq.exporters.export(s, str(out / f'{n}.stl'), tolerance=.05); cq.exporters.export(s, str(out / f'{n}.step'))
        print(f'{n}: {b.xlen:.1f} x {b.ylen:.1f} x {b.zlen:.1f} mm, {s.val().Volume() / 1000 * 1.27:.0f} g solid PETG, pieces {s.solids().size()}')
