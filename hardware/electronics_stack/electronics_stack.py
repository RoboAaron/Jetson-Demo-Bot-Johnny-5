#!/usr/bin/env python3
"""Two-level electronics stack for Johnny-5: Teensy below, ESP32 above.

The upper deck also has two channels for the isolators. They are empty now: the motor controller's wires are too short to reach them, so the
isolators moved to isolator_mount.py.

Two printed parts, base and upper_deck, and hole_check, a thin test piece. All print flat, no supports. Every machine screw and nut is from
the M1 to M2.5 pan head kit on hand: M2.5 x 10 and M1.6 x 6. No heat-set inserts.
The base replaces the April 2026 Teensy mount and has the same outline plus 1.2 mm at the board corners, because on the robot there is
a Jetson behind it, a threaded rod at one end and power cables at the other. Height is the free direction.
Either level can be turned end for end, so each USB socket can face either way.
Coordinates: wood deck is z = 0, Teensy board centred on x = y = 0, long side along x.
Run: python3 electronics_stack.py <output folder>     (needs cadquery)
"""
import sys
from pathlib import Path
import cadquery as cq

# ===================== PARAMETERS (mm) =====================
# Teensy breakout board and its fixings, from teensy_breakout_mount.py (April 2026)
pcb_len, pcb_wid, pcb_t = 65.9, 40.54, 1.54
pcb_hole_in = 2.0        # board edge to hole CENTRE, from photos of the robot (1.6 to 2.3). The first print used 1.1, which bent the screws
m16_bore, m16_slide = 2.1, 1.2           # the hole is a slot along x, so it takes 1.4 to 2.6 mm
m16_nut_w, m16_nut_h, m16_grip = 3.55, 1.8, 2.4    # nut channel, and the plastic between board and nut. A 6 mm screw goes right through the nut
pad_out = 1.2            # extra plastic outside the nut channel

# Base
length = 93.9            # same outline as the old mount
base_t = 4.0
pcb_z = 12.0             # breakout board height, same as the old mount
deck_z = 38.0            # underside of the upper deck. Teensy with USB plug is about 33.5, estimated
jetson_top = 71.65       # AGX Orin dev kit height with feet (NVIDIA). It sits on the same wood deck; stay below it
post_x0, post_y0 = 35.5, 8.0     # inner corner of each post. The gap between posts is for the USB plug
post_cx, post_cy = 41.2, 14.1    # deck screws
wood_x, wood_y = 41.0, 11.0      # wood screws: one at each end on the centre line, one inside each long side
wood_bore, wood_head = 4.0, 8.6  # flat head wood screw up to #6, countersunk flush
m25_bore, m25_nut_af = 2.8, 5.3  # M2.5 screw, and the slot for its nut (5.0 across the flats, 2.0 thick). Too narrow for the nut to turn
nut_slot, nut_drop = 2.4, 4.0    # the nut slides in from the end of the base, 4 mm below the upper deck
deck_screw = 10.0                # M2.5 x 10 pan head: 3 deck + 4 plastic + 2 nut, and 1 mm of thread past the nut

# Upper deck
deck_t = 3.0
iso_len, iso_wid, iso_t, iso_lift = 21.0, 10.0, 1.6, 5.0
iso_x, iso_y = (-14.0, 14.0), -13.0      # end to end. Teensy plugs meet in the middle, motor controller plugs at the outer ends
rail_len = 10.0
rail_in = 1.2            # rail next to the ESP32. Thin, so the zip tie passes beside the ESP32 instead of under it
esp_len, esp_wid, esp_t = 59.69, 22.86, 1.6    # SparkFun WRL-20168, from SparkFun's board file
esp_hole_in = 2.54
esp_usb_x, esp_y = -29.7, 6.5
esp_lift = 5.0           # header pins must point up or be left off
m25_nut_t = 2.2          # pocket under the deck for the ESP32's two nuts
fit = 0.3
# ===========================================================

hl, hw = length / 2, pcb_wid / 2
deck_top = deck_z + deck_t


def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1))
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cyl(x, y, z0, z1, d):
    return cq.Workplane('XY').workplane(offset=z0).center(x, y).circle(d / 2).extrude(z1 - z0)


def hexagon(x, y, z0, z1, af):
    return cq.Workplane('XY').workplane(offset=z0).center(x, y).polygon(6, af / .8660254).extrude(z1 - z0)


def slot(x, y, z0, z1):
    return cq.Workplane('XY').workplane(offset=z0).center(x, y).slot2D(m16_bore + m16_slide, m16_bore).extrude(z1 - z0)


CORNERS = [(sx, sy) for sx in (1, -1) for sy in (1, -1)]


def base():
    b = box(-hl, hl, -hw, hw, 0, base_t).cut(box(-26, 26, -14.2, 14.2, -1, base_t + 1))
    for sx, sy in CORNERS:
        b = b.union(box(sx * post_x0, sx * hl, sy * post_y0, sy * hw, 0, deck_z))
        b = b.union(box(sx * (pcb_len / 2 - 8), sx * 36, sy * (hw - 6), sy * (hw + pad_out), 0, pcb_z))   # board support, joined to the post
    for sy in (1, -1):
        b = b.union(cyl(0, sy * wood_y, 0, base_t, 15).intersect(box(-20, 20, 0, sy * hw, 0, base_t)))
    for e in (1, -1):
        b = b.edges(cq.selectors.BoxSelector((e * hl - .5, -hw - 1, -1), (e * hl + .5, -hw + 1, deck_z + 1))).edges('|Z').fillet(2)
        b = b.edges(cq.selectors.BoxSelector((e * hl - .5, hw - 1, -1), (e * hl + .5, hw + 1, deck_z + 1))).edges('|Z').fillet(2)
    for x, y in ((wood_x, 0), (-wood_x, 0), (0, wood_y), (0, -wood_y)):
        b = b.cut(cyl(x, y, -1, base_t + 1, wood_bore))
        k = (wood_head - wood_bore) / 2
        b = b.cut(cq.Workplane('XY').workplane(offset=base_t - k).center(x, y).circle(wood_bore / 2).workplane(offset=k).circle(wood_head / 2).loft())
    for sx, sy in CORNERS:
        x, y = sx * (pcb_len / 2 - pcb_hole_in), sy * (hw - pcb_hole_in)
        b = b.cut(slot(x, y, base_t, pcb_z + 1))
        z = pcb_z - m16_grip                                  # nut slides in from the open middle of the long side
        b = b.cut(box(sx * (pcb_len / 2 - 9), x + sx * (m16_slide / 2 + 1.9), y - m16_nut_w / 2, y + m16_nut_w / 2, z - m16_nut_h, z))
        x, y = sx * post_cx, sy * post_cy
        z = deck_z - nut_drop - nut_slot
        b = b.cut(cyl(x, y, z - 4, deck_z + 1, m25_bore))
        b = b.cut(box(x - sx * 3, sx * (hl + 1), y - m25_nut_af / 2, y + m25_nut_af / 2, z, z + nut_slot))     # 3 = half the nut across its corners
    for sy in (1, -1):                                       # zip tie points on the long rails, tie recessed underneath
        for x in (-15, 15):
            for dx in (-3.5, 3.5):
                b = b.cut(box(x + dx - 1.25, x + dx + 1.25, sy * 15.7, sy * 18.7, -1, 20))
            b = b.cut(box(x - 4.75, x + 4.75, sy * 15.7, sy * 18.7, -1, 1.5))
    return b


def hole_check():
    """Thin frame with the same four board holes as the base."""
    b = box(-pcb_len / 2, pcb_len / 2, -hw, hw, 0, 1.2).cut(box(-26, 26, -13, 13, -1, 2))
    for sx, sy in CORNERS:
        b = b.cut(slot(sx * (pcb_len / 2 - pcb_hole_in), sy * (hw - pcb_hole_in), -1, 2))
    return b


def upper_deck():
    d = box(-hl, hl, -hw, hw, deck_z, deck_top).edges('|Z').fillet(2)
    w = iso_wid / 2 + fit / 2
    for x in iso_x:
        for s, t in ((1, rail_in), (-1, 2)):
            x0, x1 = x - rail_len / 2, x + rail_len / 2
            d = d.union(box(x0, x1, iso_y + s * (w - 1.2), iso_y + s * (w + t), deck_top, deck_top + iso_lift))
            d = d.union(box(x0, x1, iso_y + s * w, iso_y + s * (w + t), deck_top, deck_top + iso_lift + iso_t + 1.4))
        d = d.cut(box(x - 2, x + 2, iso_y + w + rail_in, iso_y + w + rail_in + 1.8, 0, 200))   # zip tie: through here and round the deck edge
    top = deck_top + esp_lift; e = esp_wid / 2; hx = esp_usb_x + esp_hole_in
    for s in (1, -1):
        y = esp_y + s * (e - esp_hole_in)
        d = d.union(cyl(hx, y, deck_z, top, 6)).cut(cyl(hx, y, 0, 200, m25_bore)).cut(hexagon(hx, y, deck_z - 1, deck_z + m25_nut_t, m25_nut_af))
    xe = esp_usb_x + esp_len; c = top + esp_t + fit; o = e + fit + 2
    for s in (1, -1):                                        # antenna end slides under two small lips
        Y = lambda v: esp_y + s * v
        d = d.union(box(xe - 4, xe + fit + 2, Y(e - 3), Y(o), deck_z, top))
        d = d.union(box(xe - 4, xe + fit + 2, Y(e + fit), Y(o), deck_z, c + 1.6))
        d = d.union(box(xe + fit, xe + fit + 2, Y(e - 3), Y(o), deck_z, c + 1.6))
        d = d.union(box(xe - 4, xe + fit + 2, Y(e - 1), Y(o), c, c + 1.6))
    d = d.cut(box(-20, 16, 0, 12, 0, 200))                   # wires down to the Teensy, under the ESP32
    d = d.cut(box(-6, 6, 14.8, 30, 0, 200))                  # and at the back edge
    for x in (-37, 37):                                      # zip tie points at the ends for the cables that leave the stack
        for y in (-3.5, 3.5):
            d = d.cut(box(x - 2, x + 2, y - 1, y + 1, 0, 200))
    for y in (esp_y - 7, esp_y + 7):                         # zip tie round the ESP32's USB plug
        d = d.cut(box(-35, -32, y - .9, y + .9, 0, 200))
    for sx, sy in CORNERS:
        d = d.cut(cyl(sx * post_cx, sy * post_cy, 0, 200, m25_bore))
    return d


def boards():
    """Stand-ins for the real boards, for the fit check and the picture."""
    out = {}
    t = pcb_z + pcb_t
    out['teensy_board'] = box(-pcb_len / 2, pcb_len / 2, -hw, hw, pcb_z, t)
    out['teensy_tall'] = box(-31, 31, -14, 14, t, t + 19.5).union(box(-29, 29, -hw, hw, t, t + 11))
    out['teensy_usb'] = box(-70, -35.2, -6.5, 6.5, t + 9, t + 20)       # same end as the ESP32's plug: both go to the Jetson's pin side
    c = deck_top + esp_lift + esp_t + 1.6
    out['esp32_usb'] = box(-70, esp_usb_x - 1.1, esp_y - 6, esp_y + 6, c - 3.5, c + 3.5)
    z = deck_top + esp_lift; xb = esp_usb_x; e = esp_wid / 2
    p = box(xb, xb + esp_len, esp_y - e, esp_y + e, z, z + esp_t).edges('|Z').fillet(2.54)
    p = p.union(box(xb + 34, xb + 58.5, esp_y - 9, esp_y + 9, z + esp_t, z + esp_t + 3.2)).union(box(xb - 1, xb + 7, esp_y - 4.5, esp_y + 4.5, z + esp_t, z + esp_t + 3.2))
    p = p.union(box(xb + 4, xb + 19, esp_y - 6, esp_y + 6, z - 1.6, z))
    for s in (1, -1):
        p = p.cut(cyl(xb + esp_hole_in, esp_y + s * (e - esp_hole_in), 0, 200, 3.048))
    out['esp32'] = p
    for s in (1, -1):                                        # jumper plugs on upward header pins: 2.5 header + 14 plug
        out[f'esp32_plugs_{s}'] = box(xb + 8, xb + 50, esp_y + s * (e - 2.6), esp_y + s * e, z + esp_t + 3.3, z + esp_t + 16.5)
    for i, (sx, sy) in enumerate(CORNERS):                   # room for screw heads and a driver
        out[f'deck_screw_{i}'] = cyl(sx * post_cx, sy * post_cy, deck_top + .01, deck_top + 30, 6)
        out[f'board_screw_{i}'] = cyl(sx * (pcb_len / 2 - pcb_hole_in), sy * (hw - pcb_hole_in), t + .01, deck_z - .1, 3)
    return out


# Room to drive the wood screws. Only needed before the breakout board and upper deck go on
def drivers():
    return {f'wood_screw_{i}': cyl(x, y, base_t + .01, deck_z + 30, 8.6) for i, (x, y) in enumerate(((wood_x, 0), (-wood_x, 0), (0, wood_y), (0, -wood_y)))}


def parts():
    return {'base': base(), 'upper_deck': upper_deck()}


def tests():
    return {'hole_check': hole_check()}


if __name__ == '__main__':
    out = Path(sys.argv[1] if len(sys.argv) > 1 else '.'); out.mkdir(parents=True, exist_ok=True)
    for n, s in {**parts(), **tests()}.items():
        b = s.val().BoundingBox(); s = s.translate((0, 0, -b.zmin))
        cq.exporters.export(s, str(out / f'{n}.stl'), tolerance=.05); cq.exporters.export(s, str(out / f'{n}.step'))
        print(f'{n}: {b.xlen:.1f} x {b.ylen:.1f} x {b.zlen:.1f} mm, {s.val().Volume() / 1000 * 1.27:.0f} g solid PETG, pieces {s.solids().size()}')
