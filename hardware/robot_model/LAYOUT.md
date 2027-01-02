# Layout: where everything goes and why

![Overview](out/overview.png)

**Proposed 2026-12-31. Deck heights are guesses** until the robot is measured: only the top deck (9.5 in above the axle) is known.
Checked for overlaps, wire space, LiDAR view, balance and stiffness by calculation only. Numbers that change with the model are in
[PARTS.md](PARTS.md#layout-checks) and are redone on every build.

**The robot as it stands today is a separate model:** [AS_BUILT.md](AS_BUILT.md), read from photos on 2027-01-01. This page is the plan for the metal robot.

## What the photos changed

- **The real gaps are 3.0 in (77 mm) between decks 1 and 2, and 6.0 in (152 mm) between deck 2 and the top.** Stock 3 in and 6 in standoffs copy them. The plan below still uses 4 in for the lower gap.
- **The wood robot fits in 3 in** because the motor controller and buck converter hang above the battery holder with about 37 mm to share, and the bus bar sits on top of deck 2, not below it.
- **The Jetson sits against the left edge,** not in the middle. Its USB-A plugs pass beside the left end of the Teensy stack, so they need no gap behind it. The strip on its right
  holds the anti-spark switch, bus bar and fuse box.
- **The isolator mount stands at the front right corner of deck 2** (photos of 2027-01-02), between the Teensy stack and the rod, in front of the fuse box. Its foot sticks out about 7 mm past the
  front edge today. **Decided:** move the fuse box toward the bus bar, so the mount sits fully on the deck. On the wood robot 8 mm is enough. The metal deck plan in `decks.yaml` sets it 8 mm in from the
  edge, which leaves room for a small notch for the motor controller's wires, and moves the bus bar back as well.
- **Still to decide:** copy the wood layout onto the metal plates (3 in lower gap), or keep the plan below (Jetson centred, 4 in lower gap).

## The idea: one job per level

| Level | What goes there | Why |
|---|---|---|
| Upper plate, top | Mast (ahead of centre), stop button, microphone | Easy to reach. The mast is the only thing removed for travel |
| **LiDAR gap** | LiDAR upside down over the axle. **Nothing else but the four posts** | Turning on the spot does not move the sensor |
| Middle plate, top | Jetson at the rear, Teensy stack at the front, isolators on their own upright mount between the Jetson and the right wheel | As today. The weight of the mast and the Jetson roughly cancel |
| Middle plate, underside | Bus bars across the rear. Ahead of them, motor controller on the left and buck converter on the right | Short thick wires. The aluminum carries heat away. All three in one row do not fit once their wires have room to bend |
| Lower plate, top | Batteries side by side with their leads at the rear, fuses in the two rear corners, axle clamps left and right | Heavy, protected, and they slide out of the rear |
| Lower plate, underside | IMU, upside down at the centre | It works there now, and it is stiffly joined to the axle |

## Deck heights

| Gap | Needs | In the model |
|---|---|---|
| Lower to middle | **95 mm (3.7 in):** batteries 40, wires 22, buck converter about 32, mounting 1 | 4 in posts, 101.6 mm |
| Middle to upper | **112 mm (4.4 in):** Jetson 71.65, LiDAR 35, spare 5 | 6 in posts, 152.4 mm |

- Ready-made lengths are used so nothing needs cutting. Check that they can be bought before ordering plates.
- The wire runs also fit with the lower gap at 112 and 135 mm. At 83 mm five of them do not, unless the buck converter moves from above the battery.
- A higher middle plate helps balance and stiffens the upper bay. A lower one leaves more room over the Jetson.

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
suspect.** Four M6 or 1/4 in rods would let the decks sway sideways at roughly 40-50 Hz at best with these deck heights. This is a hand calculation with
a guessed rod size, not a finding.

- **Test it first, on the wood robot:** brace the sides of the lower bay (tape and thin plywood will do), then repeat one normal floor run and compare the 500 Hz recordings.
- **Metal build: 1/2 in round aluminum standoffs, threaded 1/4-20 at both ends, instead of rod.** About four times the sway frequency of bare 1/4 in rod, cleaner looking,
  and equal lengths keep the decks parallel. A short stud joins lower and upper posts through the middle plate, and button head screws hold the outer plates.
  The top plate then comes off on its own. Use at least 3/8 in of thread in each end, and blue threadlocker.
- Second choice: 1/4 in rod inside 1/2 in aluminum tube. This can also be tried on the wood robot now.
- Close the left and right sides of the lower bay with 3 mm Lexan. It stops fore/aft sway and covers the power parts. Not in the LiDAR gap.
- Upper plate: 3 mm aluminum, not 6 mm Lexan. It bends about a quarter as much and weighs about 37 g more. The mast pulls on this plate.
- Tie the mast clamp to the two front posts. The 22 Hz shake may be the mast on its base.

## Balance

- With the camera off, the model gives 0.71 kg m. The prototype measured 0.76. The mast (500 g with clamp) and Jetson (900 g) are guesses, so weigh both.
- With the mast ahead of centre, the forward/back offset is under 1 deg, for a Jetson anywhere from 870 to 1580 g. With the mast behind centre it is about 4 deg.
- Slots for the battery straps, with 15 mm of slide, trim the rest.
- **Not moving the Jetson to the top:** it would add only about 20% to the balance moment and put the most expensive part where the robot lands. 0.25 kg on the mast
  does more ([table](../../docs/STATUS_AND_GAME_PLAN.md)).

## Wiring

Every wire is drawn in the model with its real thickness and bend. The cut list and hole positions are in [WIRES.md](WIRES.md). The build fails if a
wire hits a part, bends too tightly, misses its hole or overlaps another wire.

- **Battery power stays in the lower bay.** Only the Jetson's 19 V goes up, and the Teensy's 5 V if its converter is added, through the middle plate.
- **Motor wires** leave the front of the motor controller and drop to each axle. Twist the three phases together.
- **Motor controller signals** both come up through one hole at the front right, straight into the low plugs of the isolator mount. The controller's own wires were too short to reach the
  top of the Teensy stack. Short wires on the Teensy side then run from the top plugs to its terminals. Where the controller ends up under the deck decides the length, so place both together.
- **The IMU cable** runs under the lower plate and up through the open middle of the Teensy base, about 30 mm from the nearest motor wire. It needs a cover underneath.
- **LiDAR, microphone and camera cables** come down right beside a rear post, so they block none of the LiDAR's view.
- **The Jetson stays as it is on the wood robot:** 40-pin side toward the Teensy stack, button side toward a wheel. Turning it would put the barrel plug past the edge of the deck, and
  **no plug or cable may pass the edge of the 8 x 8 in plates.** The build checks this.
- **That uses the whole depth** ([top view](out/deck2_top.png)): about 21 mm for right-angle plugs on the far side of the Jetson, Jetson 110, 24 mm for right-angle USB-A plugs, stack 43, and 5 mm
  to spare. The plug sizes are estimates. Straight plugs do not fit. The cables leave the USB-A plugs sideways, toward the wheel that the Teensy's and ESP32's USB sockets face.
- **Jetson ports** (positions from NVIDIA's own CAD model, names from its [hardware layout guide](https://docs.nvidia.com/jetson/agx-orin-devkit/user-guide/latest/hardware_layout.html)):

  | Side of the Jetson | Faces | Ports, and what uses them |
  |---|---|---|
  | 40-pin side | Front, Teensy stack | Two USB-A at the button end: Teensy, ESP32. USB-C at the other end: keep free for flashing |
  | Button side | Left wheel | Power, recovery, reset, microSD slot |
  | Port side | Rear | From the button end: barrel jack (19 V) with USB-C above it (camera), Ethernet, two USB-A (LiDAR, microphone), DisplayPort, micro-USB |
  | Black cover with the logo | Right wheel | PCIe slot behind the cover, no plugs |

- **Barrel plug and camera plug are a tight pair.** The USB-C port is 8 mm above the barrel jack, centre to centre. Use a barrel plug under 9 mm thick and a USB-C plug under 6.5 mm,
  or put the camera on a USB-A port.
- **Holding the Jetson down:** four long M2.5 screws from under the deck replace its own case screws. They are 92 mm apart front to back and 79 mm side to side, 7 mm off centre toward the
  button side ([top view](out/deck2_top.png)).
  - **Length under the head: deck thickness plus 48 to 60 mm.** For a 3 mm plate use 55 (60 also fits). Screws that fit a thick wood deck are too long for a 3 mm plate and can hit the inside of the cover.
  - The thread is only a 2.4 mm ledge in the Jetson's top cover. Tighten gently and use removable threadlocker.
  - These screws hold the Jetson's case together, so swap them one at a time.
  - Their heads sit above the motor controller, buck converter and bus bars. Fit the Jetson first, and put 3 mm spacers under the buck converter and bus bars.
  - They probably connect the plate to the Jetson's metal case. Check that the plate has no connection to battery plus, as below.
- **Jetson power** crosses under the middle plate and comes up at the left rear, because the barrel jack is at the button end of the rear side.
- **Nine cable holes,** all 19 mm (3/4 in) with a grommet. Fit small plugs through first: a USB-C plug passes, a USB-A or XT90 plug does not.

**Not drawn yet:** the battery XT90 plugs and the spare length of their leads, balance leads, the main switch, and the leads already on the motors.

- **Main fuse** within a few inches of the battery. There is none today.
- **The Teensy and ESP32 run from the Jetson's two USB-A ports beside its 40-pin header,** one cable each, for power and data. Do not join their 5 V pins together.
- **If the Jetson cuts USB power when it restarts, the robot falls.** Test it with the wheels off the ground: restart the Jetson and watch the Teensy's light. If it goes out, add the
  5 V converter (space is kept for it) and cut the Teensy's VUSB-VIN pad, so USB carries data only.
- **The ground comes back through the Jetson.** The buck converter is not isolated, so its USB cable joins the Teensy to battery minus again. The UART isolators still stop
  back-feed. To keep the Teensy side fully separate, use an isolated 5 V converter and a USB isolator.
- **Aluminum conducts.** Rubber grommets in every cable hole, insulating standoffs under every board, a thermal pad that insulates under the motor controller,
  and no plate used as a wire. Check for an open circuit from each plate to battery plus before first power.

## Bumpers and falling

- With a 25 mm bumper the robot comes to rest leaning about 30 deg on its bumper, instead of on the plate edge at 40 deg. The motor cutoff is 25 deg, so it does not interfere.
- 8 in plates with 25 mm bumpers are 10 in deep. The usual airline limit is 9 in outside.
  **Make the bumpers clip off.** Plates 7 in deep are too short for the Jetson, the Teensy stack and their plugs.
- FAA: each battery is 92.5 Wh, under the 100 Wh limit. They fly in the cabin with their terminals covered. Bigger packs would need airline approval.

## Decide or measure before drilling

1. Which layout to copy, see above. Then check the photo measurements by hand: deck gaps and rod positions.
2. Bumpers that come off, or 7 in plates. Measure the inside of the bag.
3. Which sides of the Jetson take in and blow out air. The Teensy stack is about 10 mm in front of it.
4. Outer size and screw holes of the motor controller, axle clamps, buck converter, bus bars, fuses, switch and mast clamp. Screw holes of the Jetson.
5. Weight of the Jetson, and of the mast with its clamp.
