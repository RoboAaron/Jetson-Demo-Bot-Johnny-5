# Electronics stack: Teensy, ESP32, and the isolator mount

![Assembled and exploded views](assembly.png)

Three parts: `base` holds the Teensy, `upper_deck` carries the ESP32, and `isolator_mount` stands on its own and holds the two isolators. About 64 mm tall with cables plugged in. The Jetson dev kit behind it is
71.65 mm tall and sits on the same wood deck, so there is about 7.5 mm to spare. Keep wire loops within that.

## Status, 2027-01-01

- **`base`, first print: does not fit.** The board's screw holes are about 2.0 mm in from its edges, not 1.1 mm, so the screws leaned and the nuts would not go on.
  The new version moves the holes, makes them slots, and lets a 6 mm screw go right through its nut. **Not printed yet.** The 2.0 mm was measured from photos, so print
  `hole_check` first.
- **`upper_deck`, first print: fits, keep using it.** The new version only makes the zip ties easier to thread and adds a tie point for the ESP32's USB plug.

- **`isolator_mount`, new 2027-01-01. Not printed yet.** The motor controller's wires were too short to reach the isolators on the upper deck. Same channels as the
  upper deck, which fit. The upper deck does not need a reprint: leave its two isolator channels empty.

## Isolator mount

![Isolator mount](isolator_mount.png)

- 47 mm wide, 31 mm deep, 46.5 mm tall. With plugs and wire bends, keep about 40 mm of depth free.
- **Motor controller plugs at the bottom, Teensy plugs at the top.** The names are on the front. On the isolators, the Teensy side is marked 1 (`VDD1`, `GND1`).
- **Print:** `isolator_mount.stl` in PETG, 0.2 mm layers, 4 walls, no supports, flat on its back as exported.
- **Needs:** 2 flat head wood screws (#6 or smaller), 2 zip ties up to 2.5 mm wide, and up to 4 more for the wires.
- **Fit it:** plug everything in and hold the mount where the motor controller's wires reach with some slack. Mark the two holes, then screw it down before the isolators go in.
  Push each isolator into its channel, and run a zip tie over the chip, through the slots on both sides and round the back. Snug, not tight.
- Tie the wires down too: slots above the isolators for the Teensy wires, and on the foot for the motor controller wires.
- **Where, on the wood robot:** photos show the top of deck 2 is full. Proposed: **upside down under deck 2 at the front right,** back against the right edge, plugs facing the
  motor controller ([drawing](../robot_model/out/as_built_spacing.png)). The motor controller row is then next to the deck, and the labels read upside down. The model leaves about 32 mm for plugs and bends, less
  than the 40 mm above, so hold it there with everything plugged in before drilling. Keep it clear of the right motor's wires.
- **Wood screws must not poke through the deck.** Each must be shorter than 4 mm plus the deck thickness.
- Keep the two sides' wires apart, and never join their grounds here.

## Why it has this shape

| What the robot needs | What the design does |
|---|---|
| Jetson right behind, threaded rod at one end, power cables at the other | Same outline as the old mount, plus 1.2 mm at the board corners. It only grows upward |
| Terminals and their wires on both long sides | Long sides stay open. Posts are only at the corners |
| Teensy and ESP32 both on USB cables to the USB-A ports on the Jetson's 40-pin side | Both plugs at the same end, through a 16 mm gap between the posts. Either level can be turned end for end |
| Held to a wood deck with wood screws | Four countersunk holes, so the heads sit flush |
| No heat-set inserts | Plain M3 nuts slide into slots in the posts |
| Motor controller wiring kept apart from Teensy wiring | Isolators on their own mount: motor controller plugs low, Teensy plugs high |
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
- A zip tie for each USB plug. Isolator mount hardware is listed above

## Assemble

1. Power off and unplug the batteries. Photograph the wiring.
2. Unscrew the Teensy breakout board from the old mount. Leave its wires in the terminals. Remove the old mount.
3. Screw the base to the wood. The wood screw holes are the same as in the first print.
4. Set the breakout board on the base with the Teensy's USB and the ESP32's USB facing the same wheel.
   The USB-A plugs sit between the Jetson and this stack, so leave about 24 mm there ([LAYOUT.md](../robot_model/LAYOUT.md#wiring)). Slide an M1.6 nut in sideways under each corner with tweezers, then put the screw in.
   Start all four before tightening any. Snug is enough.
5. Slide the M3 nuts into the slots at the ends of the posts.
6. Slide the ESP32's antenna end under the lips, then screw down its USB end. The isolators go on their own mount.
7. Connect the wires, then fit the upper deck with the four M3 screws. Unplug the ESP32's USB to reach the screw beside it.
8. With both USB cables plugged in, join the ESP32 and Teensy only by GND and the two signal wires. Do not join their 5 V pins.

Sizes are at the top of `electronics_stack.py` and `isolator_mount.py`. Rebuild with `python3 electronics_stack.py .` and `python3 isolator_mount.py .` (needs `cadquery`).
