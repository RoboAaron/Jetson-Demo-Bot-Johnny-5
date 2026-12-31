# Layout: where everything goes and why

![Overview](out/overview.png)

**Proposed 2026-12-31.** Checked for overlaps, LiDAR view, balance and stiffness by calculation only. Numbers that change with the model are in
[PARTS.md](PARTS.md#layout-checks) and are redone on every build.

## The idea: one job per level

| Level | What goes there | Why |
|---|---|---|
| Upper plate, top | Mast (ahead of centre), stop button, microphone | Easy to reach. The mast is the only thing removed for travel |
| **LiDAR gap** | LiDAR upside down over the axle. **Nothing else but the four posts** | Turning on the spot does not move the sensor |
| Middle plate, top | Jetson at the rear, Teensy stack at the front | As today. The weight of the mast and the Jetson roughly cancel |
| Middle plate, underside | Bus bars and fuses at the rear, motor controller in the centre, buck converter at the front | Short thick wires. The aluminum carries heat away |
| Lower plate, top | Batteries side by side, axle clamps left and right | Heavy, protected, and they slide out of the front |
| Lower plate, underside | IMU, upside down at the centre | It works there now, and it is stiffly joined to the axle |

## LiDAR gap

- The STL-19P measures 27.2 mm from its mounting face and is 35 mm tall.
- **Middle plate top to upper plate underside must be at least 112 mm (4.4 in):** Jetson 71.65 + LiDAR 35 + 5 spare.
- Cables to the upper plate go up along a post, inside the angle that post already blocks.
- The beam is about 11.6 in above the floor. Feet, cables, thresholds and low boxes are below it, so **the camera must find those**.
- The robot leans to drive, so the beam hits the floor ahead: at 5.6 m with 3 deg of lean, at 2.1 m with 8 deg. The software must use
  the IMU's lean to ignore those readings, or it will map walls that are not there.
- Upside down, left and right swap. Fix it once: either in the driver's scan direction or in the robot description, not both. Test with one box on the left.

## Stiffness

Something on the prototype flexes near 50 Hz, which limits the balance gains ([notes](../../docs/STATUS_AND_GAME_PLAN.md)). **Bare threaded rods are a
suspect.** Four M6 or 1/4 in rods would let the decks sway sideways at about 30 Hz (lower bay) and 63 Hz (upper bay) at best. This is a hand calculation with
a guessed rod size, not a finding.

- **Test it first, on the wood robot:** brace the sides of the lower bay (tape and thin plywood will do), then repeat one normal floor run and compare the 500 Hz recordings.
- Metal build: put each rod inside a 10 mm aluminum tube, clamped between the plates.
- Close the left and right sides of the lower bay with 3 mm Lexan. It stops fore/aft sway and covers the power parts. Not in the LiDAR gap.
- Upper plate: 3 mm aluminum, not 6 mm Lexan. It bends about a quarter as much and weighs about 37 g more. The mast pulls on this plate.
- Tie the mast clamp to the two front posts. The 22 Hz shake may be the mast on its base.

## Balance

- With the camera off, the model gives 0.79 kg m. The prototype measured 0.76. The mast (500 g with clamp) and Jetson (900 g) are guesses, so weigh both.
- With the mast ahead of centre, the forward/back offset is under 1 deg, for a Jetson anywhere from 870 to 1580 g. With the mast behind centre it is about 4 deg.
- Slots for the battery straps, with 15 mm of slide, trim the rest.
- **Not moving the Jetson to the top:** it would add only about 15% to the balance moment and put the most expensive part where the robot lands. 0.25 kg on the mast
  does more ([table](../../docs/STATUS_AND_GAME_PLAN.md)).

## Wiring

| Wires | Path |
|---|---|
| Battery to bus bars to motor controller | Up the rear. Plus and minus twisted together |
| Motor phases and Hall | Motor controller's front end, out to the sides, straight down to the axle. Twist the three phases together |
| Motor controller signals | From its side plugs up round the plate edge to the isolators' outer ends. Left to left, right to right |
| IMU | Up the front left post, twisted, away from the rear and the motor wires |
| LiDAR, camera, microphone | Down a front post to the Jetson |

- **Main fuse** within a few inches of the battery. There is none today.
- **The Teensy needs its own 5 V converter.** If it runs from the Jetson's USB, a Jetson restart makes the robot fall.
- **The ground comes back through the Jetson.** The buck converter is not isolated, so its USB cable joins the Teensy to battery minus again. The UART isolators still stop
  back-feed. To keep the Teensy side fully separate, use an isolated 5 V converter and a USB isolator.
- **Aluminum conducts.** Rubber grommets in every cable hole, insulating standoffs under every board, a thermal pad that insulates under the motor controller,
  and no plate used as a wire. Check for an open circuit from each plate to battery plus before first power.

## Bumpers and falling

- With a 25 mm bumper the robot comes to rest leaning about 30 deg on its bumper, instead of on the plate edge at 40 deg. The motor cutoff is 25 deg, so it does not interfere.
- 8 in plates with 25 mm bumpers are 10 in deep. The usual airline limit is 9 in outside.
  **Either make the bumpers clip off, or cut the plates 7 in deep.** The Jetson and Teensy stack need about 6.3 in, so 7 in is possible but tight.
- FAA: each battery is 92.5 Wh, under the 100 Wh limit. They fly in the cabin with their terminals covered. Bigger packs would need airline approval.

## Decide or measure before drilling

1. Real height of each deck, rod size and rod positions.
2. Bumpers that come off, or 7 in plates. Measure the inside of the bag.
3. Which sides of the Jetson take in and blow out air. The Teensy stack is about 10 mm in front of it.
4. Screw holes of the Jetson, motor controller, axle clamps, buck converter, bus bars and mast clamp.
5. Weight of the Jetson, and of the mast with its clamp.
