# Johnny-5: Goals, Requirements and Roadmap

_Last updated: 2026-12-29. For today's state and next steps, see [status and game plan](STATUS_AND_GAME_PLAN.md)._

What the robot must do, where it stands, and the order of work. Task status lives in the
[backlog](delivery/backlog.md); the 8 demos are listed in the [project overview](../robotics_project_overview.md).

Items marked **(proposed)** are engineering recommendations that have not been formally agreed yet.
Items marked **(estimate)** are calculated, not measured on the robot.

## 1. Goals

1. Balance reliably with no one touching it, and hold its place on sloped floors.
2. Work in normal indoor and outdoor places, including trade shows: bumps, slopes, thresholds and carpet.
   It should handle nearly any indoor obstacle **except stairs**. It does not need to be an off-roader.
3. Be driven and steered by the Jetson for the 8 demos.
4. Be easy to maintain. A hardware change should mean re-measuring, not weeks of re-tuning.
5. Move from the wood prototype to a metal and Lexan robot of similar dimensions.
6. Fit in an airline carry-on by removing and refitting only the mast. This keeps the batteries low, and few cables should run
   down from the top deck. The LIDAR also limits what can move. The top deck is 9.5 in (24 cm) above the axle center.

**Speed:** the long-term target is about 8 mph (3.6 m/s). The first target is 0.5 m/s **(proposed)**, which
matches the current Nav2 limit. Firmware limits today: 1 m/s command, 2 m/s per-wheel overspeed cutoff.

**Test setup on 2026-12-28:** wood prototype with the mast fitted. The depth camera is off to protect it during testing.

## 2. Where it must work

Estimates assume 12-16 kg and scale from about 0.8 deg of lean measured on a floor of about 1 deg.

| Obstacle | Needs (estimate) | Status on 2026-12-28 |
|---|---|---|
| Garage or sidewalk slope, 1-2 deg | 0.8-1.6 deg lean | Set C now allows 2.5 deg of lean trim. Holds 1 deg in simulation, 2 deg only loosely. Floor untested |
| Wheelchair ramp up to 1:12 (4.8 deg) | About 4 deg lean, about 1 A per wheel | Not possible with the 2.5 deg limit |
| 1/4 in sharp edge | 2-5 A per wheel from a standstill | Needs some speed at the 3 A setting |
| 1/2 in beveled threshold | 3-7 A and up to 25 deg lean from a standstill if hit like a sharp edge; the bevel helps | Not from a standstill (tilt cutoff is 25 deg) |
| 1.25 in cable ramp | Depends on the ramp's slope | Not possible yet |
| Carpet, elevator gaps, turning on a slope | To be tested | Unknown; steering is not implemented |

### Changes needed (proposed)

- Raise the lean limit in steps to about 6-8 deg. 2.5 deg passed a four-push test on level floor, slopes untested.
- Allow short current bursts above 3 A after checking motor and controller limits.
- Detect a stuck wheel, and stop the lean correction building up while it is stuck ([plan](CONTROL_PLANS.md#1-stuck-wheels)).
  Do this before raising the lean limit.
- Implement steering ([plan](CONTROL_PLANS.md#3-jetson-control)). The firmware parses `STEER=` but does not use it.
- Before public use: bumpers or a kickstand, a wireless stop button and a low speed limit.
  Every safety cutoff currently makes the robot fall.

### Acceptance tests (proposed)

Each passes when done 20 times in a row without a fall. Use a spotter and a loose safety strap.

- Stand 10 minutes on flat floor, on carpet, and facing up, down and across a 1:12 ramp, with a gentle push each way every 2 minutes.
- Start, stop and turn around on that ramp.
- Cross 1/4 in and 1/2 in thresholds and a cable ramp, straight and at an angle.
- Recover from a firm push on each surface.
- Stop within 0.5 m from 0.5 m/s, including downhill.

## 3. Control approach

**Keep:** the Teensy balances and the Jetson plans; the 500 Hz angle loop with gyro damping; current
control; safety latches; hardware-free tests and CI.

**Change (proposed):** stop hand-tuning gains run by run. Measure the robot, fit a simple model, and calculate
gains for tilt, tilt rate, position and speed together (LQR). Keep today's controller as a fallback.

**How runs are judged:** by pushes, rolling, stopping and slopes, not by standing still. On 2026-12-28 the robot
stood for almost 5 minutes with its motors unpowered. See the
[tuning rules](delivery/4/BALANCE_TUNING_ROADMAP.md#rules-for-every-tuning-run-added-2026-12-28).

**Position hold** was tried in simulation on 2026-12-28 and rejected, because it rocked more with the gains of that day.
With the stronger damping and speed gains found on 2026-12-29 it helps in simulation, so it is now in the firmware as
`Set C (3)`. In its first floor run it returned to within 3-29 cm of its spot after three pushes.

**Not planned for now:** an extra Kalman filter (the BNO085 already fuses its sensors), a D term on the
velocity loop, and Isaac Sim for balance tuning.

## 4. Order of work

1. **Done:** 2 m/s overspeed cutoff, 400 kHz IMU bus, 200 Hz gyro and the 500 Hz recorder all work on the robot.
2. **Done:** calculated gains, heading hold and position hold (`Set C`) work on flat floor.
3. **Next:** the same push test facing uphill and downhill, then a higher current limit
   ([game plan](STATUS_AND_GAME_PLAN.md#game-plan)).
4. Take the measurements (section 6), fit the model and calculate the gains. The model must include motor friction
   and sensor delays, and the controller needs an integral term (LQI) to hold on a slope ([review](reviews/gemini_review_20261229.md)).
5. Add steering, and move heading hold to a compass-free IMU mode ([plan](CONTROL_PLANS.md#2-heading-without-the-compass)).
6. Pass the acceptance tests on the prototype, starting with flat floor and mild slopes.
7. Rebuild in metal and Lexan, repeat the recording and step 4, and re-run the tests.

**Known Jetson gaps:** listed with the staged plan in [CONTROL_PLANS.md](CONTROL_PLANS.md#3-jetson-control). They can be
fixed without the robot.

## 5. IMU connection

**Finding:** the firmware asks for 400 kHz I2C, but the bus runs at **100 kHz**. `Adafruit_BusIO` calls
`Wire.begin()` again after `Wire.setClock(400000)`, which resets the speed. A register read on 2026-12-27
confirmed it. The wire and the sensor board are not what set today's speed.

At 100 kHz the bus is about 80% busy (estimate). At 400 kHz it would be about 20%.

**Decision (2026-12-28):** try I2C at 400 kHz first. The firmware now sets the clock again after every IMU start or
reset. It ran on the floor with 0 errors, so it now boots at 400 kHz. The GUI's `100/400 (8)` button switches speed while disarmed.
400 kHz is the sensor's I2C limit.

- Adafruit's board has 10k pull-ups, which are weak for 400 kHz. If errors appear, add about 2.2k-3.3k from SDA and SCL to 3.3 V.
- Keep the cable short, with SDA and SCL each paired with ground, away from the motor wires.
- Test in this order: disarmed, wheels raised, then on the floor. Go back to 100 kHz if IMU faults appear.

**Move to SPI if** 400 kHz I2C still faults with good wiring, or if more than about 200 Hz is needed. The metal
rebuild is the natural time to do it.

**Correction to the SPI history:** `SPI_WIRING_GUIDE.md` has the two data wires reversed. Per
[Adafruit's pinout](https://learn.adafruit.com/adafruit-9-dof-orientation-imu-fusion-breakout-bno085), `SDA` is
MISO (sensor out) and `DI` (`ADO` on the Teyleten board) is MOSI (sensor in). Many
variations were tried on the old board without success, so the cause of that failure is still unknown. Use
Adafruit's pinout for any new SPI wiring.

## 6. Measurements needed

Disconnect the batteries but leave them mounted. Measure with the mast on and nothing on top.

**Decision (2026-12-28):** keep the top of the mast light, with no camera and no dummy weight, until the robot is
trusted. When the camera goes on, weigh it with its mount, recalculate the gains and repeat the stand and push
tests. Against the measured 0.76 kg m, the 89 g camera alone at about 1.3 m would add roughly 15%, and more with its mount.

| Measurement | How | Value |
|---|---|---|
| Total weight | Weigh yourself holding the robot, then subtract your weight | **8.85 kg** (19.5 lb, from two pairs of readings, good to about 0.1 kg) |
| Wheel motor weight | Weigh one if easy to remove, otherwise use the listed weight | 1.776 kg each, with tire (cable partly resting on the table) |
| Balance moment | Lay the robot down with both wheels on equal bins and the middle of the mast resting on a tared kitchen scale, mast level. Reading x axle-to-scale distance | **0.76 kg m** (2026-12-29: 1168, 1167, 1164 g at 25 5/8 to 25 3/4 in). Distance is from the axle center, by eye. The 346 g board was tared, and an untared reading near 1500 g agrees |
| Rolling distance | Mark a tire, roll 2 or more turns, measure | About 41 in for 2 turns: 0.521 m per turn, 83 mm radius. The firmware uses 82.5 mm, which is 0.5% less, so no change needed |
| Track width | Between tire centers | 10 7/8 to 11 in (0.28 m) |
| Motor flux linkage (L / R) | Read it in VESC Tool. Do not re-run motor detection | 0.01202 Wb for one motor, from a VESC Tool config saved 2025-09-06 (0.231 ohm, 286 uH, 30 poles). Which motor is not recorded. Gives about 0.27 N m per amp (calculated). Confirm on both |
| Response | 500 Hz recording: settle, then 3-4 gentle pushes each way with a slack cable | |

**Part weights** (kitchen scale, 2026-12-29). Wires touching the table make some readings slightly off.

| Part | Weight |
|---|---|
| HRB 5S 5000 mAh battery, each (the robot uses 2) | 616 g |
| 6.5 in hub motor with tire, each (the robot uses 2) | 1776 g |
| Motor axle clamp with 4 bolts, one set | 171 g |
| Dual motor controller with leads | 179 g |
| Buck converter | 224 g |
| OAK-D Pro camera, no mount or cable | 89 g |
| Coil of 12 AWG wire | 72 g |
| Two fuse holders with 40 A and 60 A fuses, together | 57 g |
| Inline fuse holder | 24 g |
| XT90 connector | 8 g |

These help estimate wheel inertia and plan the rebuild. They do not replace the total weight and balance moment above, because
the frame, mast, Jetson and remaining wiring are not included.

## 7. Moving to metal and Lexan

- **Carries over:** electronics, firmware, safety features, tests, tuning GUI and Jetson code.
- **Redo:** section 6 measurements, calculated gains and balance angle.
- Mount the IMU in the same place and direction, on something stiff.
- Put insulating standoffs under every board. Aluminum can short a circuit that wood could not.
- Expect more vibration than with wood, and repeat the recording.
- Photograph and label the wiring before taking the prototype apart.
- Weigh new parts first. Strapping weights to the prototype can preview the new balance.
