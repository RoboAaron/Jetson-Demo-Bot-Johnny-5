# Johnny-5: current state and game plan

_As of 2026-12-31. The settling fix passed its floor test. 4 A passed a short push test. A faster-settling Set C passed a four-push floor test on level floor. The phone page works on a real phone, not wired to the robot yet. Update this page after each session._

**In one line:** it balances, holds its heading and **comes back toward its spot after a push**. After ten pushes in
a row it rested within 5.5 in (14 cm) of the tape every time, usually settling in about 20 s. It has not been tested on a slope, and it cannot steer or drive yet.

Details: [goals](PROJECT_GOALS_AND_ROADMAP.md), [tuning method and results](delivery/4/BALANCE_TUNING_ROADMAP.md),
[later control work](CONTROL_PLANS.md), [outside-review prompt](reviews/external_review_prompt_20261229.md).

## Where each part stands

| Part | State | Evidence |
|---|---|---|
| IMU link | Solved | 400 kHz I2C, tilt and gyro at 200 Hz, no new errors in any floor run today |
| 22 Hz shake | Greatly reduced | Notch on the damping signal: 2.1 to 0.5 deg/s standing, same run (`fast_20261229_145439`) |
| 50 Hz shake | Not seen with the shake filter on (40 or 25 Hz) | Filter off: 15-22 deg/s near 53 Hz. On: 0.5 or less in 5 recordings. Always on. Margin not measured |
| Balance after a light push | Works | Set A (Kp 1.5, Kd 0.120): no buzz and no falls. It rolls 0.4-0.9 m |
| Heading | Works on flat floor | Yaw Kp 0.05: net change of 2 deg or less in 4 runs, swings of 10-23 deg. Turned 20-140 deg without it |
| Position | **Works on level floor** | Ten pushes, all within 14 cm of the tape, median settling 20 s (`robot_log_20261231_100947`) |
| Setpoint | Solved | By hand 0.75 and 0.9 deg facing opposite ways on one spot. Use 0.80 |
| Slopes | Untested | Lean correction is limited to 2.5 deg, was 1.5. In simulation 1.5 deg cannot hold a 2 deg slope |
| Safety | Partly done | Tilt, overspeed, sensor and motor-link cutoffs work, but every cutoff makes the robot fall. No wireless stop |
| Steering and driving | Phone page and Teensy side built, neither flashed | [Simulated](WIRELESS_DRIVING_PLAN.md) on level floor, turning not simulated. `STEER=` on USB is still ignored |
| Physical measurements | Started | [Measured](PROJECT_GOALS_AND_ROADMAP.md#6-measurements-needed): 8.85 kg, balance moment 0.76 kg m, wheels, track. Motor strength is from a 2025 config for one motor |

## Settings in use

| Setting | Value |
|---|---|
| Setpoint / current limit | 0.80 deg / **4.0 A**, set by key `3`. Floor tested with two gentle and two firmer pushes |
| Angle loop | Kp 1.50, Ki 0, Kd 0.120 on gyro rate, 22 Hz notch and shake filter on, 500 Hz. Shake filter 25 Hz |
| Set A outer loop (fallback) | Vel Kp 3.0, Vel Ki 0.60, 20 Hz, lean limit 1.5 deg |
| Set C outer loop, before 2026-12-31 14:54 | Vel Kp 4.0, position 1.0 deg/m, position integral 0.1 deg/s/m, lean limit 1.5 deg |
| **Set C outer loop, on the robot now** | Vel Kp 6.0, position 2.0 deg/m, position integral 0.05 deg/s/m, lean limit 2.5 deg |
| Heading hold | Kp 0.05 A/deg, no Ki or Kd, limited to 30% of the current limit |
| Off | Wheel match |

## Ten-push floor test of the settling fix: passed (2026-12-31)

`robot_log_20261231_100947.txt`, Set C, 0.80 deg, 3.0 A, one 595 s armed run. Tape readings are the user's, + is forward.

| Push | Tape, in | Robot's reading, in | Settled in |
|---|---|---|---|
| 1 forward | 0 | -2.2 | 27 s |
| 2 backward | +1 | -1.4 | 19 s |
| 3 forward | +5 | +3.0 | 20 s |
| 4 backward | +5.5 | +3.7 | 33 s |
| 5 forward | 0 | -1.8 | 23 s |
| 6 backward | +3.5 | +1.3 | 27 s |
| 7 forward | +3 | +0.5 | 17 s |
| 8 backward | -0.5 | -1.8 | 14 s |
| 9 forward, too hard, pulled by hand | +3 | +0.7 | 16 s |
| 10 backward | 0 | -2.0 | 20 s |

- **Settling:** time from the push until it stayed within 2 cm of where it came to rest. Median 20 s, 9 of 10 within 30 s. It was
  watched for 22-77 s after that. The previous firmware took 47-122 s on 2026-12-29, measured less strictly.
- **Position:** every tape reading is within 0.15 m (5.9 in). The tape sat a steady 2.1 in from the robot's own spot (spread 0.3 in), so its
  wheel count agrees well with the tape.
- **Shaking and faults:** 42-60 Hz gyro 0.25 deg/s or less in the worst second of all five recordings today. No cutoffs, no new sensor or motor-link errors.
- **Not perfectly clean:** push 9 was held by hand, so nine count as hands off. That push also touched the 3 A limit. The waits were under 60 s for most pushes.
- **Direction to check before driving:** the first roll in the log was backward for the pushes called forward, and the reverse. The tape signs do agree with the log.
- It also stood still for 1608 s (27 min) in an earlier run the same morning, with no fault.

## Slow settling: cause and fix (2026-12-30, simulated first)

- **Cause:** in the 23:26 log it broke loose at about +1.0 and -0.9 deg of command, so the floor was nearly level and it needed almost no
  learned lean. The rule blamed only 0.4 deg on friction and kept about 0.6 deg as "slope". Rolling takes only 0.3-0.45 deg, so that was
  enough to carry it through its spot and out the other side, over and over.
- **Fix:** 0.7 deg is now blamed on friction (`POS_HOLD_NUDGE_FRICTION`). Nothing else about position hold changed.
- **The simulation now sticks like Johnny-5.** With the old rule it reproduces the overshoot and the 1-2 minute settling.
  Repeat it with `python3 tests/firmware/measured_robot/settle.py`.

48 simulated robots not used to choose the setting, no falls:

| Floor | Settled within 30 s, old / new | Rested within 0.15 m, old / new |
|---|---|---|
| Level | 40% / 88% | 65% / 100% |
| 1 deg slope | 85-88% / 77-79% | 46-48% / 52-58% |
| Setpoint off by 0.5 deg | 33% / 23% | 62% / 98% |

**Still weak on slopes.** About half stop more than 0.15 m away on 1 deg, and it can be slower when the setpoint is off.
Slopes probably need more lean than the 1.5 deg limit.

**Floor test (passed, see above):** Set C, 0.80 deg, 3.0 A, level floor, ten gentle pushes, hands off, at least 60 s each. Pass: all ten within 0.15 m, most settled
within 30 s.

## Position hold floor test (15:59, 69 s, Set C)

| Push | Rolled to | Came to rest | Time from push to rest |
|---|---|---|---|
| 1, forward at 19 s | 0.81 m past its spot | **3 cm** from its spot | 13 s |
| 2, backward at 35 s | 0.59 m behind | **29 cm** short, then sat still until the next push | 10 s |
| 3, forward at 52 s | 0.91 m past | **5 cm** from its spot, still until disarmed | 13 s |

**Good:** no catches show in the log, heading ended 2 deg from where it started, no buzz (0.9 deg/s RMS standing), no new
sensor errors, and the command peaked at 2.63 A in the 500 Hz recording, which covers the last push. The user judged it a clear success.

**To improve, not blocking:**

- **It sticks short of its spot.** After arming it crept back 0.36 m and sat there for 13 s, and it stopped 29 cm short after
  push 2. The wheels held still with up to about 0.8 A applied, so friction is the likely cause. The learned trim was slowly
  building to free it.
- **Pushes send it far.** It rolled about 1.2 m in total on each forward push. Both started while it was stuck behind its spot with
  0.6-0.7 deg of learned forward lean stored, which likely added to the roll. Leave at least 1.5 m clear each way.
- **Model check:** simulation said it would end about 0.2 m away (it did as well or better twice, slightly worse once) and
  roll 0.6 m out (it rolled 0.8-0.9 m). The pushes were not measured, so distances are only loosely comparable.

It is one run on one spot. The logs cannot rule out a steadying hand.

## Faster Set C floor test: passed on level floor (2026-12-31, 14:55)

`robot_log_20261231_145445`, 66 s, 4 A, four pushes. Stayed up, no fault, no lost sensor or motor data. Shaking 42-60 Hz in the last 20 s:
0.26 deg/s, against 0.24 before.

| Push (peak speed) | Rolled | Swung past by | Within 15 cm for good after |
|---|---|---|---|
| 1 (0.29 m/s) | 0.22 m | 0.17 m | 7 s |
| 2 (0.30 m/s) | 0.45 m | 0 | **Not before push 3, 13 s later**: stuck 0.25 m short |
| 3 (0.80 m/s) | 1.20 m | 0.39 m | 14 s |
| 4 (0.26 m/s) | 0.25 m | 0 | 5 s |

- Old Set C, hardest push (0.67 m/s): rolled 1.23 m, swung 0.94 m past, 18 s. The new one took a faster shove and did better on all but distance.
- Rested within 2 cm of its spot after pushes 1, 3 and 4 (wheel distance, not tape).
- It still overshoots more than simulated, and the lean limit was active for 2.4 s on push 3.
- **What is left is friction:** after push 2 the wheels crept and stuck for about 9 s while the robot leaned about 1 deg toward its spot.
- The overspeed shutoff at 14:55:10 was the wheels-raised check: wheels ran up to 2.4 m/s with nothing to push on, and the motors cut off.
- Only four pushes. Slopes and driving are still simulated only.

## 4 A push test, and what limits settling (2026-12-31)

Set C, 4 A, `robot_log_20261231_143718` from 14:41:21. Two gentle pushes, then two firmer ones. Stayed up, no fault, no 50 Hz shaking in
the last 20 s (0.23 deg/s), wheels matched within 0.18 m/s, current reached 4.0 A only briefly.

| Push | Rolled | Swung past the spot by | Within 15 cm for good after |
|---|---|---|---|
| 1 gentle | 0.65 m | 0.23 m | not before push 2, 17 s later (rested 0.17 m away) |
| 2 gentle | 0.61 m | 0 | 21 s |
| 3 firmer | 1.23 m | **0.94 m** | 18 s |
| 4 firmer | 1.06 m | 0.19 m | 15 s, run ended |

**Computing is not the limit.** The loop runs at 500 Hz with no late or lost data, and 5 ms less delay in simulation changes nothing.
The slow part is the position rule: 1 deg of lean per metre against 4 deg per m/s of braking means it returns at about a quarter of the
remaining distance each second. Near the spot that lean is also too small to beat wheel friction. After firm pushes the 1.5 deg lean limit
held it for 4-7 s, and the learned lean built up on the way, which caused the 0.94 m swing.

Simulated on 24 robots with sticking wheels, level floor, median time until within 15 cm for good. The last row is now in Set C:

| Settings | Gentle (3 N) | Firm (5 N) | Swing past, firm |
|---|---|---|---|
| Now: position 1, speed 4, integral 0.1, lean 1.5 deg | 11 s | 44 s | 0.43 m |
| Only lean 2.5 deg | 10 s | 47 s | 0.45 m |
| Only position 2 | 7 s | 25 s | 0.28 m |
| Position 2, speed 6, integral 0.1, lean 1.5 deg | 8 s | 12 s | 0.10 m |
| Position 2, speed 6, integral 0.05, lean 2.5 deg | 9 s | 9 s | 0.00 m |

**Slope, driving and stuck-wheel check of the last row** (24 robots a case, 72 for the hardest pushes, 36 for stuck wheels):

| Case | Old Set C | New Set C |
|---|---|---|
| 1 deg slope, 5 N: within 15 cm for good, median | Not within 60 s | 34-37 s |
| 1 deg slope, 5 N: rests from its spot, median | 0.26-0.29 m | 0.09 m |
| 2 deg slope | **Rolls away** | Holds, about 0.3 m off, slowly |
| Let go at 0.1 / 0.2 m/s, level: worst roll-on | 0.27 / 0.50 m | 0.16 / 0.35 m |
| Let go at 0.1 m/s, down 2 deg: worst roll-on | **17 m, ran away** | 0.66 m |
| Wheels held 6 s after a push, then freed: top speed, worst | 0.32 m/s | 0.33 m/s |
| Falls, 6 N on level, 1 and 2 deg | 0 | 0 |
| Falls, 7 N uphill on 1 deg | 21 of 72 | 23 of 72 |
| Falls, 7 N uphill on 2 deg | 34 of 72 | **52 of 72** |

- **Worse:** a very hard uphill push on a 2 deg slope. The old one was already rolling backwards there, which is not holding.
- Damping gain margin before 50 Hz shaking is unchanged in simulation: none of 18 models shake at 1.5 times the gain, 4 do at 1.75.
- Still weak: driving up a 1 deg slope at 0.1 m/s covers only about 0.15 m in 6 s, because the wheels stick.
- Turning, wheel slip and bumps are not modelled. The lean limit was raised before full stuck-wheel handling, on the strength of the
  held-wheel result above.

**Set C can now be saved.** Before this run the Teensy lost power for 20 s and came back in the old saved settings: 3 A, half the damping,
no position or heading hold. Key `k` now stores position hold too. After flashing: press `3`, then `k`, once.

## Current limit: 4 A (2026-12-31, simulated)

The user asked to raise it. Key `3` now sets 4.0 A. The hard ceiling stays 5 A, and turning stays capped at the tested 0.9 A.

| One 0.15 s push at 1 m up, 18 simulated robots | Fell at 3 A | Fell at 4 A | Fell at 5 A |
|---|---|---|---|
| 5 N | 1 | 0 | 0 |
| 6 N | 16 | 0 | 0 |
| 7 N | 18 | 8 | 0 |
| 8 N | 18 | 18 | 2 |

- Shaking starts at the same damping gain at 3, 4 and 5 A in simulation, so the higher limit does not use up margin there.
- A gentle push looks the same. **A hard push rolls 3-4 m** before it stops, so the room and the cable are the limit now. Wheel slip is not modelled.
- Floor check: a few gentle pushes, then slightly firmer ones with clear space. Stop if it buzzes.

## Earlier reasoning for staying at 3 A

- With the gains we kept (Sets A and C), the command never reached 3 A in 7 floor runs. The peak was 2.76 A and typical use was
  about 0.5 A. **The limit is not why it wanders.**
- It did reach 3 A for 0.1 s or so in two earlier runs at Kd 0.060, and for 0.4-0.8 s during Set B's 50 Hz bursts. During a
  burst, a higher limit would only have made the shaking stronger.
- In simulation, 3 A and 5 A behave the same for a light push. For a push 2.2 times harder, 6% fell at 3 A and none at
  4 A or 5 A. More current is therefore useful headroom for hard pushes, bumps and ramps, not a fix for position.
- **Slip (estimate, needs the measurements):** 5 A gives about 19-32 N per wheel. Dry concrete should hold about 35-47 N, but
  dusty, polished or wet floors may hold only about 20 N. Slip matters more as the limit goes up, and it also corrupts
  position hold, because the wheel counters keep counting.

**Raise it in 0.5 A steps, to 4 A and then 5 A (the firmware ceiling), when all of these are true:**

1. Set C passes at 3 A on flat floor (**done**) and facing uphill and downhill.
2. No burst of shaking appears at the limit.
3. A recording shows the command sitting at 3 A during a real recovery, or the next test needs it (firm push, bump, ramp).

Changing it also raises the heading correction limit, which is 30% of it. Repeat the wheels-raised check and a light push at
each step. Above 5 A needs the motor and controller limits checked first.

## Game plan

| Step | Do | Done when |
|---|---|---|
| 1 | **Done:** Set C, 3 pushes on the floor | Passed on 2026-12-29: 3, 29 and 5 cm |
| 2 | **Floor tested. Filter-always-on build not flashed yet:** safety and margin patch, same gains ([Gemini](reviews/gemini_review_20261229_position_hold.md) and [ChatGPT](reviews/chatgpt_review_20261229_position_hold.md) reviews) | Calm flat-floor run with no 50 Hz shaking (**done with the filter on**). Flash the new build: filter always on, now at 25 Hz |
| 3 | Basic [measurements](PROJECT_GOALS_AND_ROADMAP.md#6-measurements-needed): weight, balance moment, track width, wheel travel, motor flux linkage | Numbers written down |
| 4 | The push test facing uphill, then downhill, at 3 A | Within about 0.3 m each time with no setpoint change |
| 5 | Refit the model (**shaking done**, position not yet) | It agrees that Set B is worse than Set A (**done**), and it predicts a new recording |
| 6 | **Rock-solid balance:** calculate gains for accurate position and less sticking | Ten gentle pushes in a row, hands off, each resting within 0.15 m. **Met on level floor 2026-12-31** (one of the ten was held by hand) |
| 7 | [Wireless control, phone first](WIRELESS_DRIVING_PLAN.md): steering, stop, 0.2 m/s then 0.5 m/s. [Both reviews are in](reviews/wireless_reviews_20261229.md): bench work can start once the floor test is repeated | Starts, stops and turns without leaving its lane |
| 8 | Raise current to 4 A, then 5 A. Firmer pushes, with something to catch a fall | No bursts, no wheel slip |
| 9 | Stuck-wheel handling, then a higher lean limit and more speed | Handles thresholds and mild ramps |
| 10 | Camera and lidar on, then the metal and Lexan rebuild | Re-measure, recalculate and repeat the tests each time |

**Order set by the user on 2026-12-29:** solid balance first, then wireless control, then hard pushes. Fall protection waits until then.

**Gains are now locked.** No more changes by feel. If step 4 fails, go to step 5 and calculate. The sticking is best handled there
too, because friction compensation needs a measured friction value.

**Hold the slope test until the always-on build is on the robot.** Set A and C use 80% of the damping gain that set off Set B's 50 Hz
shaking. The real margin is not measured, and it may be thin.

## Floor test of the patch (19:41, Set C, 3 A)

| | Shake filter off, 54 s | Shake filter on, 56 s |
|---|---|---|
| 42-60 Hz gyro, last 19 s | 15-22 deg/s, peak near 53 Hz | 0.1-0.4 deg/s |
| At the 3 A limit | 6-20% of every second | About 0.1 s, during one push |

- **Filter off:** the shaking began about 1 s after a push and lasted 28 s, until disarm. The 15:59 run on the old firmware,
  also without the filter, did not do this. Sending commands at 500 Hz is the main suspect, from one run.
- **Filter on:** pushes rolled 0.65 m, 0.66 m and 0.96 m from its spot and rested about 24, 19 and 34 cm away. It swung up
  to 0.64 m past its spot, then stuck. Push 3 hit 3 A, so the pushes are not comparable with 15:59.
- **Result:** the filter is now always on, with no switch.

## The rebuilt simulation (2026-12-29)

`python3 tests/firmware/measured_robot/check.py` runs the real firmware on a robot built from the measurements. It replaces
the old simulation, which was too heavy and left out the motors' push back on the body.

- **Something flexes near 50 Hz.** During the shaking the gyro saw about 9-10 deg/s per amp. A rigid robot would show about 0.4.
  What flexes is not known: the sensor mount, decks, mast or tires.
- **It matches the shaking.** 18 versions of the robot are quiet for Sets A and C on the old firmware, shake for Set B and for
  500 Hz commands without the filter, and are quiet with it. Those five cases were used to pick them, along with the shaking
  frequency (within 3 Hz of 50 and 53). So this is a good fit, not yet a prediction of a new run.
- **Rocking also matches:** 1-2 Hz, with similar wheel movement for each degree of tilt.
- **Not trusted for position yet.** It comes to rest about 0.5 m from its spot. The robot managed 0.03-0.34 m.
- **Not included:** floor slope, turning, and the 22 Hz wobble.

| Shake filter | Versions that shake at Kd x1.25 / x1.5 / x1.75 / x2 (of 18) |
|---|---|
| 40 Hz (floor tested) | 3 / 15 / 18 / 18 |
| 30 Hz | 0 / 4 / 11 / 18 |
| 25 Hz | 0 / 0 / 4 / 9 |
| 20 Hz | 0 / 0 / 0 / 0 |

Push recovery was the same with all four. **The firmware is now set to 25 Hz and stayed calm on the floor.** 20 Hz looks better here, but it sits next to the
22 Hz wobble, which this simulation leaves out.

## Stuck-wheel fix floor test (23:24-23:34, Set C, 3 A, firmware `e4006d3`)

`robot_log_20261229_232607.txt`, one armed run, four gentle pushes, no cutoffs:

| Push | User's tape | Robot's own reading | Farthest | Time to settle | Crossed its spot |
|---|---|---|---|---|---|
| 1 forward | +3.5 in | +0.09 m | 1.15 m | 47 s | 2 times |
| 2 backward | -3 in | -0.07 m | 0.54 m | 122 s | 9 times |
| 3 forward | under +2 in | +0.09 m | 0.56 m | 121 s | 9 times |
| 4 backward | under +2 in | +0.07 m | 0.52 m | 95 s | 4 times |

- **Rest position: passed**, four of four within 0.15 m. The plan asks for ten.
- **Settling: too slow.** It sticks, nudges itself loose, overshoots and repeats. It broke loose at about 1.0 deg of lean both ways,
  and the learned lean swung between about -0.5 and +0.7 deg. The cause is under [slow settling](#slow-settling-cause-and-fix-2026-12-30-simulated-not-floor-tested) above.
- **Bug found in `robot_log_20261229_232309.txt`:** at 23:24:24 a forward push freed the wheels against a full backward nudge. The code credited
  the nudge and cut the learned lean from 0.79 to 0.16 deg. The robot stopped 0.30 m behind its spot (tape: -21.25 in from where it had been standing).
  Fixed: nothing is learned when the wheels move against the nudge. The new test fails on the old code and passes now. **Not flashed yet.**
- In simulation that fix makes little difference overall (rests within 0.15 m: flat about the same, slopes from 2 points better to 6 worse across batches). It corrects a real error but is not a cure
  for the slow settling. (An early try at counting more of the nudge as friction looked no better, because the simulated wheels did not stick like the real ones yet.)

## Fix for breaking loose and rolling past (in `e4006d3`)

While the wheels are stuck, the learned lean (trim) is now frozen. A separate nudge grows at 0.3 deg/s, up to 1.0 deg, until the robot
moves. Then the nudge is dropped, except anything over 0.4 deg (0.7 since 2026-12-30), which is kept as lean a slope needs. Within 0.10 m of its spot it stands still.

The simulation needed tires that grip the floor as well as motor friction before it got stuck and broke loose by itself like the robot did.
Old and new firmware on 36 simulated robots, three 2-3 N pushes each:

| | Old | New |
|---|---|---|
| Flat: rests within 0.15 m | 59% | 68% |
| Flat: typical farthest from its spot | 0.67 m | 0.54 m |
| Flat: breaks loose by itself, per run | 2.5 | 1.4 |
| 1 deg slope, both ways: rests within 0.15 m | 55% / 42% | 54% / 49% |
| Wheels blocked 15 s, then freed: typical movement | 0.50 m | 0.62 m |
| Falls or cutoffs | 0 | 0 |

**An improvement, not a cure.** It is slightly worse after being blocked. An uncapped nudge was much worse there (1.03 m), hence the 1.0 deg cap.
All tests pass and it compiles.

## 25 Hz shake filter floor test (21:20-21:30, Set C, 3 A)

`robot_log_20261229_211933.txt`, four armed runs, 570 s in total. **Not a clean run:** the user repositioned the robot often.

- **Shaking: passed.** 42-60 Hz gyro stayed at 0.5 deg/s or less in all four 500 Hz recordings, which cover the last 20 s of each run.
  No new sensor or motor-link errors, and no cutoffs.
- **Position: failed.** By its own wheel count it rested 0-0.55 m from its spot. Tape readings were +4.5, +21.5, +27.5 and +22 in. The tape
  and the robot's own spot were not the same place: for the last two, the robot read about +6 and +8 in. So the tape numbers are
  not its error, and four values cannot be matched reliably to the log.
- **It breaks loose by itself, then ends up on the other side.** While friction holds it, the learned trim keeps building.
  - Run 3: still for 51 s at -0.17 m, trim grew to +0.92 deg, then it moved to +0.55 m. No push shows in the gyro.
  - Run 4: near +0.20 m for about 40 s, trim fell to -0.37 deg, then it moved to -0.53 m. No push shows either.
- ChatGPT's review warned about trim building while stuck. It was put off because the old simulation showed little difference. That was wrong.

**Next:** fix the stuck-trim behavior in the measured-robot simulation, checked first against these two events. Then one clean repeat.

## Goal: much stronger pushes

The user wants it to take much harder pushes than the gentle ones so far. Simulated with Set C and a 25 Hz shake filter, one
0.15 s push at 1 m up, 9 robots. The hardest floor push so far (24 deg/s of tipping) compares to about 3 N here.

| Current limit | Stayed up through | Fell at | Farthest roll, lean limit 1.5 deg (now) | Same, lean limit 3 deg |
|---|---|---|---|---|
| 3 A | 5 N | 6 N (7 of 9) | 4.6 m | 2.8 m |
| 4 A | 6 N | 8 N | 4.0 m | not run |
| 5 A | 8 N | 10 N | 7.7 m | 4.4 m |

Current decides whether it stays up. The lean limit decides how far it rolls, because it caps how hard it can brake. A faster
lean change (0.35 deg per 50 ms) added little. Change one at a time: shake filter, then current, then lean limit. Wheel slip,
hands and floor slope are not in these numbers, and wheel speed reached 1.6 m/s against the 2.0 m/s cutoff.

## Goal: fast, precise, and survives an accidental hard tap

The user chose hoverboard motors for precise movement at fairly high speed, and does not want an accidental hard tap to crash it.
**What limits this is lean and weight placement, not motor speed.** To brake, the robot must lean back, and its low weight gives
little braking per degree. All of this is calculated or simulated, not floor tested.

Stopping distance while holding a steady lean (leaves out the time to lean and recover):

| Lean while braking | From 1 m/s | From 2 m/s | From 3 m/s |
|---|---|---|---|
| 1.5 deg (limit now) | 4.2 m | 17 m | 38 m |
| 3 deg | 2.1 m | 8.4 m | 19 m |
| 8 deg | 0.8 m | 3.1 m | 7.1 m |
| 8 deg, batteries 60 cm higher | 0.6 m | 2.3 m | 5.2 m |

Moving both batteries (1.23 kg) up, with the same gains, 25 Hz shake filter and 3 deg lean limit. Assumes they sit at axle height
now and that the flexing does not change, which moving them could do:

| | 5 A: stayed up through (9 of 9) | 5 A: roll after an 8 N push | 3 A: stayed up through (9 of 9) |
|---|---|---|---|
| Now | 8 N | 4.4 m | 5 N |
| 30 cm higher | 8 N (10 N: 5 of 9) | 1.9 m | 5 N (6 N: 8 of 9) |
| 60 cm higher | 10 N (12 N: 8 of 9) | 1.2 m | 6 N (8 N: 5 of 9) |

The hardest floor push so far is about 3 N here. Weight up high also means a harder fall, so decide this for the metal rebuild and
only try it on the prototype once there is a wireless stop and something to catch a fall. Going faster also needs a new
speed cutoff (2.0 m/s now), command limit (1 m/s now), and an outer loop designed for driving instead of standing.

### Weight placement that still fits a carry-on

The user ruled out easy battery moves (LIDAR position, cables, carry-on size), so the battery rows above are for comparison only.
Weight on the mast comes off with it. Same simulation (5 A, 3 deg lean limit, 25 Hz filter):

| Added weight | Stayed up through (9 of 9) | Roll after an 8 N push |
|---|---|---|
| None | 8 N | 4.4 m |
| 1 kg on the top deck (24 cm) | 8 N | 2.8 m |
| 2 kg on the top deck | 8 N | 1.9 m |
| 0.25 kg on the mast at 1.2 m | 10 N | 1.8 m |
| 0.5 kg on the mast at 0.9 m | 10 N | 1.5 m |
| 0.5 kg on the mast at 1.2 m | 12 N | 1.3 m |
| 0.75 kg on the mast at 1.2 m | 12 N | 1.0 m |

Fit the camera first and re-measure, because it adds weight at the best height anyway. Added mast weight will lower the 22 Hz
wobble, which this simulation leaves out, so the notch must be rechecked. Nothing goes on the mast until the wireless stop and
fall protection are in place.

### What the form factor limits

Calculated from the measurements, not floor tested. Pitch inertia is uncertain, so tipping speed is a range.

| | Now | Verdict |
|---|---|---|
| Balancing | A lean doubles in about 0.16-0.20 s; the controls react in roughly 0.01-0.03 s | Not the limit |
| Speed-up and braking | 0.080 m/s2 per deg of lean, 47% of the 0.171 a very top-heavy robot gets. 60% with 0.5 kg on the mast at 1.2 m | Main limit for fast driving |
| Stop from 3.6 m/s at 15 deg of lean | 5.4 m (4.2 m with the mast weight), about 3.6 A per wheel to hold | Needs a far higher lean limit than 1.5 deg |
| Fast turns | Tips sideways at about 8 m/s2; tires grip to roughly 6-8 (assumed) | Good: low weight helps |

Today's limits are the flexing near 50 Hz, friction, the 1.5 deg lean limit and 3 A, not the shape.

## The safety and margin patch (2026-12-29)

Gains are unchanged. What is different:

- **Gains and filters are locked while armed.** The tilt filter can no longer be turned down far enough to freeze the angle.
- **Position hold checks its wheel counters properly.** One counter restart is ignored. A frozen, backwards or repeatedly
  jumping counter switches the hold off and passes the learned lean to the velocity loop. Arming clears an old verdict.
- **Balancing gets current first.** Heading correction only uses what is left under the limit.
- **Heading hold starts clean** at every arming.
- **Motor commands go out at 500 Hz** instead of 200 Hz.
- **Shake filter:** 40 Hz low-pass on the damping signal. It was optional in this patch and is always on since the floor test.

| 60 simulated robots, real firmware, 3 A | Before | After |
|---|---|---|
| Average age of the motor command | 3.3 ms | 0.75 ms |
| Light push: farthest from its spot / where it ended | 0.60 / 0.20 m | 0.60 / 0.21 m |
| Push twice as hard: fell | 1 | 1 (2 with the shake filter) |
| Wheel counter freezes | Kept rolling, 1.4 m in the last 4 s | Stops, 0.13 m in the last 4 s |

**Estimated 50 Hz margin** (rough loop model, one fitted delay): 0.3 dB before, about 1.6 dB with 500 Hz commands, 2.8 dB
with the shake filter as well. Aim for 6 dB eventually. The simulation has no 50 Hz shaking in it and no turning, so only the
floor can confirm the margin. **The floor test disproved the 1.6 dB figure:** without the filter it shook. The new counter check would not have tripped in the 15:59 floor run, compared second by second.

## What we have been wrong about

Kept here so reviewers and future sessions do not repeat it.

- **"Lower Kd to stop the buzz."** Wrong direction. It needed more damping plus a notch.
- **The simulated robots were far too top-heavy.** Their balance moment was 1.2 kg m or more by design. The real one measured
  0.76 on 2026-12-29. Treat every earlier simulation result, including gain and current comparisons, as a rough guide until the refit.
- **"Late gyro data causes the 22 Hz shake."** Doubling the gyro rate did not move the frequency.
- **"The left wheel is faster, so learn a fixed correction."** The faster side changed between runs.
- **"The setpoint moved."** Hand readings vary by a few tenths of a degree with floor, facing direction and friction.
- **"Standing still means it is balanced."** It once stood almost 5 minutes with the motors unpowered.
- **"500 Hz motor commands alone add margin."** Estimated, then it shook on the floor without the shake filter.
- **Set B looked best in simulation** but burst into 50 Hz shaking on the robot. The model leaves out whatever causes that.
- **Position hold was rejected on 2026-12-28** because it rocked more in simulation with the gains of that day. With
  today's gains it helped in simulation, and then on the robot.

- **The simulation's tilt filter ran too fast,** which made its tilt data about 10 ms too fresh. Found and fixed on
  2026-12-29. The position hold and current limit results here were redone with the fix. Older gain tables were not.

## Not known yet

- Real inertia and friction, and motor torque per amp under load. The model still uses wide guesses until the refit.
- What physically shakes at 22 Hz and at 50 Hz. The simulated margin at 50 Hz is only about 1.25-1.5 times today's Kd.
- How it behaves on ramps, carpet and bumps, or with wheel slip.
- When the robot is touched in a run. The logs cannot show hands, so some "recoveries" may include help.
