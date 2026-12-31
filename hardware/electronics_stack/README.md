# Electronics stack: Teensy, isolators, ESP32

![Assembled and exploded views](assembly.png)

**Two-level version, not printed yet.** Two parts: `base` replaces the old Teensy mount, and `upper_deck` carries the isolators and ESP32.
It has the same 93.9 x 40.5 mm outline as the old mount and stands about 64 mm tall with cables plugged in. The Jetson dev kit behind it is 71.65 mm tall and sits on the
same wood deck, so there is about 7.5 mm to spare. Keep wire loops within that.

## Why it has this shape

| What the robot needs | What the design does |
|---|---|
| Jetson right behind, threaded rod at one end, power cables at the other | Same outline as the old mount. It only grows upward |
| Terminals and their wires on both long sides | Long sides stay open. Posts are only at the corners |
| USB cable out of one end | 16 mm gap between the end posts |
| Held to a wood deck with wood screws | Four countersunk holes, so the heads sit flush |
| No heat-set inserts | Plain M3 nuts slide into slots in the posts |
| Motor controller wiring kept apart from Teensy wiring | Teensy plugs meet in the middle, motor controller plugs are at the outer ends |
| ESP32 Wi-Fi | Antenna end is clear of the screws. Face the ESP32 side away from the Jetson |
| Service | Four screws lift the whole upper deck off to reach the terminals |

## Check first

1. The Teensy, with its USB plug, must be under 37 mm above the wood (about 33.5 mm, estimated). Measure this before printing `base`.
2. ESP32 header pins must point up, or be left off. If they point down, the design has to change: raising
   the board would put it above the Jetson.
3. **Wood screws must not poke through the wood deck. The motor controller is right below it.**
4. The upper deck sits in front of the Jetson's vent slots. Watch the Jetson's temperature the first time it runs hard.

## Print

PETG, 0.2 mm layers, 4 walls, no supports, both parts flat side down as exported. Print `upper_deck` first: it is small, and the
ESP32 and isolators can be test-fitted on it without taking anything off the robot.

## Hardware

- 4 M3 x 12 screws and 4 M3 nuts (upper deck)
- 2 M2.5 x 10 (or x 12) screws and nuts (ESP32)
- 4 flat head wood screws, #6 or smaller. The old ones may fit
- The 4 M1.6 x 6 screws and nuts from the old mount
- 2 zip ties up to 2.5 mm wide

## Assemble

1. Power off and unplug the batteries. Photograph the wiring.
2. Unscrew the Teensy breakout board from the old mount. Leave its wires in the terminals. Remove the old mount.
3. Press the M1.6 nuts into the base from below. Screw the base to the wood. The holes are in new places, so mark and drill small pilot holes.
4. Screw the breakout board to the base.
5. Slide the M3 nuts into the slots at the ends of the posts.
6. On the upper deck, zip tie each isolator over its chip. Slide the ESP32's antenna end under the lips, then screw down its USB end.
7. Connect the wires, then fit the upper deck with the four M3 screws.

Sizes are at the top of `electronics_stack.py`. Rebuild with `python3 electronics_stack.py .` (needs `cadquery`).
