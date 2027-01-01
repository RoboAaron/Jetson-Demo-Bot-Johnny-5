# Electronics stack: Teensy, isolators, ESP32

![Assembled and exploded views](assembly.png)

Two parts: `base` holds the Teensy, and `upper_deck` carries the isolators and ESP32. About 64 mm tall with cables plugged in. The Jetson dev kit behind it is
71.65 mm tall and sits on the same wood deck, so there is about 7.5 mm to spare. Keep wire loops within that.

## Status, 2027-01-01

- **`base`, first print: does not fit.** The board's screw holes are about 2.0 mm in from its edges, not 1.1 mm, so the screws leaned and the nuts would not go on.
  The new version moves the holes, makes them slots, and lets a 6 mm screw go right through its nut. **Not printed yet.** The 2.0 mm was measured from photos, so print
  `hole_check` first.
- **`upper_deck`, first print: fits, keep using it.** The new version only makes the zip ties easier to thread and adds a tie point for the ESP32's USB plug.

## Why it has this shape

| What the robot needs | What the design does |
|---|---|
| Jetson right behind, threaded rod at one end, power cables at the other | Same outline as the old mount, plus 1.2 mm at the board corners. It only grows upward |
| Terminals and their wires on both long sides | Long sides stay open. Posts are only at the corners |
| Teensy and ESP32 both on USB cables to the USB-A ports on the Jetson's 40-pin side | Both plugs at the same end, through a 16 mm gap between the posts. Either level can be turned end for end |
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

PETG, 0.2 mm layers, 4 walls, no supports, both parts flat side down as exported. Print `hole_check` first
(2 g). Lay it under the breakout board: all four screws must drop straight through. If not, measure from the board's edge to the centre of a hole and change `pcb_hole_in`.

## Hardware

- 4 M3 x 12 screws and 4 M3 nuts (upper deck)
- 2 M2.5 x 10 (or x 12) screws and nuts (ESP32)
- 4 flat head wood screws, #6 or smaller. The old ones may fit
- The 4 M1.6 x 6 screws and nuts from the old mount
- 2 zip ties up to 2.5 mm wide for the isolators, and one for each USB plug

## Assemble

1. Power off and unplug the batteries. Photograph the wiring.
2. Unscrew the Teensy breakout board from the old mount. Leave its wires in the terminals. Remove the old mount.
3. Screw the base to the wood. The wood screw holes are the same as in the first print.
4. Set the breakout board on the base with the Teensy's USB and the ESP32's USB facing the same wheel.
   The USB-A plugs sit between the Jetson and this stack, so leave about 24 mm there ([LAYOUT.md](../robot_model/LAYOUT.md#wiring)). Slide an M1.6 nut in sideways under each corner with tweezers, then put the screw in.
   Start all four before tightening any. Snug is enough.
5. Slide the M3 nuts into the slots at the ends of the posts.
6. Take the ESP32 off the upper deck. For each isolator, run a zip tie over the chip, down the small slot beside the rail, and back round the deck's front edge. Snug, not tight:
   it presses on the chip. No hot glue needed. Then slide the ESP32's antenna end under the lips, then screw down its USB end.
7. Connect the wires, then fit the upper deck with the four M3 screws. Unplug the ESP32's USB to reach the screw beside it.
8. With both USB cables plugged in, join the ESP32 and Teensy only by GND and the two signal wires. Do not join their 5 V pins.

Sizes are at the top of `electronics_stack.py`. Rebuild with `python3 electronics_stack.py .` (needs `cadquery`).
