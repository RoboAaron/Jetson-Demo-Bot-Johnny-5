# Electronics stack: Teensy, ESP32, and the isolator mount

![Assembled and exploded views](assembly.png)

Three parts: `base` holds the Teensy, `upper_deck` carries the ESP32, and `isolator_mount` stands on its own and holds the two isolators. About 64 mm tall with cables plugged in. The Jetson dev kit behind it is
71.65 mm tall and sits on the same wood deck, so there is about 7.5 mm to spare. Keep wire loops within that.

## Status, 2027-01-02

Every machine screw and nut now comes from the M1 to M2.5 pan head kit on hand. No M3 screws are needed.

- **`base`, version 3: not printed yet.** The upper deck now bolts on with **M2.5 x 10** screws and M2.5 nuts. The nut slots are smaller and higher, so the screw goes right through the nut with about
  1 mm to spare. An older base does not work with these screws: its slots are too wide to hold an M2.5 nut and too low for a 10 mm screw. The board holes are still the 2.0 mm ones
  measured from photos, so print `hole_check` first.
- **`upper_deck`, first print: fits, keep using it.** Its 3.4 mm corner holes also take M2.5 screws, because the heads are about 5 mm wide. Version 3 has closer 2.8 mm holes and easier zip tie slots. Optional.
- **`isolator_mount`, version 1: printed and on the robot.** It stands on deck 2 at the front right with the front of its foot past the deck's edge, so its two screw holes missed the wood and a new hole was made.
- **`isolator_mount`, version 2: not printed yet.** Made for that position. See below.

## Isolator mount

![Isolator mount](isolator_mount.png)

- **Where:** top of deck 2, front right, back against the fuse box, plugs facing forward. About 7 mm of the foot sticks out past the front edge, so the motor controller's wires come straight up in front of the deck.
- **The screws are back over the wood:** 12 mm from the back of the mount and 34.8 mm apart, which leaves about 8 to 12 mm of wood in front of them. They sit outside the isolators, so a long #2 Phillips
  screwdriver reaches them with the boards and plugs in place.
- Same 47 mm width, 31 mm depth and 46.5 mm height as version 1, and the same channels for the isolators. The isolators sit 4 mm closer together.
- The three zip tie points on the foot are past the edge of the deck, so a tie can go round the foot.
- **Motor controller plugs at the bottom, Teensy plugs at the top.** The names are on the front. On the isolators, the Teensy side is marked 1 (`VDD1`, `GND1`).
- **Print:** `isolator_mount.stl` in PETG, 0.2 mm layers, 4 walls, no supports, flat on its back as exported.
- **Needs:** 2 wood screws, #6 (flat or pan head), 2 zip ties up to 2.5 mm wide for the isolators, and a few more for the wires.
- **Fit it:** stand it in place with the motor controller's wires plugged in and some slack. Mark both holes, take it away and drill small pilot holes, because the screws are near the edge of the plywood.
  Screw it down, push in each isolator, and run a zip tie over each chip and round the back. Snug, not tight.
- **Wood screws must not poke through the deck.** Each must be shorter than 4 mm plus the deck thickness: about 16 mm (5/8 in) for the 12 mm plywood.
- Keep the two sides' wires apart, and never join their grounds here.

## Why it has this shape

| What the robot needs | What the design does |
|---|---|
| Jetson right behind, threaded rod at one end, power cables at the other | Same outline as the old mount, plus 1.2 mm at the board corners. It only grows upward |
| Terminals and their wires on both long sides | Long sides stay open. Posts are only at the corners |
| Teensy and ESP32 both on USB cables to the USB-A ports on the Jetson's 40-pin side | Both plugs at the same end, through a 16 mm gap between the posts. Either level can be turned end for end |
| Held to a wood deck with wood screws | Four countersunk holes, so the heads sit flush |
| No heat-set inserts, and only screws from the kit on hand | Plain M2.5 nuts slide into slots in the posts |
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

All from the M1 to M2.5 pan head kit, except the wood screws and zip ties:

- 4 M2.5 x 10 screws and 4 M2.5 nuts (upper deck to base). The 8 mm ones are too short
- 2 M2.5 x 10 screws and 2 M2.5 nuts (ESP32)
- 4 M1.6 x 6 screws and 4 M1.6 nuts (Teensy board to base)
- 4 flat head wood screws, #6 or smaller. The old ones may fit
- A zip tie for each USB plug. Isolator mount hardware is listed above

## Assemble

1. Power off and unplug the batteries. Photograph the wiring.
2. Unscrew the Teensy breakout board from the old mount. Leave its wires in the terminals. Remove the old mount.
3. Screw the base to the wood. The wood screw holes are the same as in the first print.
4. Set the breakout board on the base with the Teensy's USB and the ESP32's USB facing the same wheel.
   The USB-A plugs sit between the Jetson and this stack, so leave about 24 mm there ([LAYOUT.md](../robot_model/LAYOUT.md#wiring)). Slide an M1.6 nut in sideways under each corner with tweezers, then put the screw in.
   Start all four before tightening any. Snug is enough.
5. Slide the M2.5 nuts into the slots at the ends of the posts.
6. Slide the ESP32's antenna end under the lips, then screw down its USB end. The isolators go on their own mount.
7. Connect the wires, then fit the upper deck with the four M2.5 x 10 screws. Snug is enough: these are small screws. Unplug the ESP32's USB to reach the screw beside it.
8. With both USB cables plugged in, join the ESP32 and Teensy only by GND and the two signal wires. Do not join their 5 V pins.

Sizes are at the top of `electronics_stack.py` and `isolator_mount.py`. Rebuild with `python3 electronics_stack.py .` and `python3 isolator_mount.py .` (needs `cadquery`).
