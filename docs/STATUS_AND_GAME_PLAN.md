# Johnny-5: current state and game plan

_As of 2026-12-29, after the 15:59 floor test of position hold. Update this page after each session._

**In one line:** it balances, holds its heading and **returns to its spot after a push**, shown in one 69 s floor run with
three pushes. It has not been tested on a slope, and it cannot steer or drive yet.

Details: [goals](PROJECT_GOALS_AND_ROADMAP.md), [tuning method and results](delivery/4/BALANCE_TUNING_ROADMAP.md),
[later control work](CONTROL_PLANS.md), [outside-review prompt](reviews/external_review_prompt_20261229.md).

## Where each part stands

| Part | State | Evidence |
|---|---|---|
| IMU link | Solved | 400 kHz I2C, tilt and gyro at 200 Hz, no new errors in any floor run today |
| 22 Hz shake | Greatly reduced | Notch on the damping signal: 2.1 to 0.5 deg/s standing, same run (`fast_20261229_145439`) |
| Balance after a light push | Works | Set A (Kp 1.5, Kd 0.120): no buzz and no falls. It rolls 0.4-0.9 m |
| Heading | Works on flat floor | Yaw Kp 0.05: net change of 2 deg or less in 4 runs, swings of 10-23 deg. Turned 20-140 deg without it |
| Position | **Works, first floor run** | Set C came to rest 3, 29 and 5 cm from its spot after three pushes (`robot_log_20261229_155749`). Needs repeating |
| Setpoint | Solved | By hand 0.75 and 0.9 deg facing opposite ways on one spot. Use 0.80 |
| Slopes | Untested | Lean correction is limited to 1.5 deg, about enough for a 1-2 deg floor (estimate) |
| Safety | Partly done | Tilt, overspeed, sensor and motor-link cutoffs work, but every cutoff makes the robot fall. No wireless stop |
| Steering and driving | Not built | `STEER=` is parsed but ignored |
| Physical measurements | Not taken | Weight, balance moment and motor strength are all still estimates |

## Settings in use

| Setting | Value |
|---|---|
| Setpoint / current limit | 0.80 deg / 3.0 A |
| Angle loop | Kp 1.50, Ki 0, Kd 0.120 on gyro rate, 22 Hz notch on, 500 Hz |
| Set A outer loop (fallback) | Vel Kp 3.0, Vel Ki 0.60, 20 Hz, lean limit 1.5 deg |
| **Set C outer loop (in use)** | Vel Kp 4.0, position 1.0 deg/m, position integral 0.1 deg/s/m, same lean limit |
| Heading hold | Kp 0.05 A/deg, no Ki or Kd, limited to 30% of the current limit |
| Off | Wheel match |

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

## Current limit: stay at 3 A for now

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
| 2 | **Built and simulated, not flashed:** safety and margin patch, same gains ([Gemini](reviews/gemini_review_20261229_position_hold.md) and [ChatGPT](reviews/chatgpt_review_20261229_position_hold.md) reviews) | Tests pass (**done**), then a calm flat-floor run with no 50 Hz shaking |
| 3 | Basic [measurements](PROJECT_GOALS_AND_ROADMAP.md#6-measurements-needed): weight, balance moment, track width, wheel travel, motor flux linkage | Numbers written down |
| 4 | The push test facing uphill, then downhill, at 3 A | Within about 0.3 m each time with no setpoint change |
| 5 | Refit the model | It predicts a new recording, and it agrees that Set B is worse than Set A |
| 6 | Wireless stop and fall protection | Works before any test with more energy |
| 7 | Raise current to 4 A, then 5 A. Firmer pushes | No bursts, no wheel slip |
| 8 | Steering and slow driving (0.5 m/s) | Starts, stops and turns without leaving its lane |
| 9 | Stuck-wheel handling, then a higher lean limit | Handles thresholds and mild ramps |
| 10 | Camera and lidar on, then the metal and Lexan rebuild | Re-measure, recalculate and repeat the tests each time |

**Gains are now locked.** No more changes by feel. If step 4 fails, go to step 5 and calculate. The sticking is best handled there
too, because friction compensation needs a measured friction value.

**Hold the slope test until step 2 is on the robot.** Set A and C use 80% of the damping gain that set off Set B's 50 Hz
shaking. The real margin is not measured, and it may be thin.

## The safety and margin patch (2026-12-29, not on the robot yet)

Gains are unchanged. What is different:

- **Gains and filters are locked while armed.** The tilt filter can no longer be turned down far enough to freeze the angle.
- **Position hold checks its wheel counters properly.** One counter restart is ignored. A frozen, backwards or repeatedly
  jumping counter switches the hold off and passes the learned lean to the velocity loop. Arming clears an old verdict.
- **Balancing gets current first.** Heading correction only uses what is left under the limit.
- **Heading hold starts clean** at every arming.
- **Motor commands go out at 500 Hz** instead of 200 Hz.
- **Shake filter, `Toggle (q)`:** optional 40 Hz low-pass on the damping signal. Off at power-up, disarmed only.

| 60 simulated robots, real firmware, 3 A | Before | After |
|---|---|---|
| Average age of the motor command | 3.3 ms | 0.75 ms |
| Light push: farthest from its spot / where it ended | 0.60 / 0.20 m | 0.60 / 0.21 m |
| Push twice as hard: fell | 1 | 1 (2 with the shake filter) |
| Wheel counter freezes | Kept rolling, 1.4 m in the last 4 s | Stops, 0.13 m in the last 4 s |

**Estimated 50 Hz margin** (rough loop model, one fitted delay): 0.3 dB before, about 1.6 dB with 500 Hz commands, 2.8 dB
with the shake filter as well. Aim for 6 dB eventually. The simulation has no 50 Hz shaking in it and no turning, so only the
floor can confirm the margin. The new counter check would not have tripped in the 15:59 floor run, compared second by second.

## What we have been wrong about

Kept here so reviewers and future sessions do not repeat it.

- **"Lower Kd to stop the buzz."** Wrong direction. It needed more damping plus a notch.
- **"Late gyro data causes the 22 Hz shake."** Doubling the gyro rate did not move the frequency.
- **"The left wheel is faster, so learn a fixed correction."** The faster side changed between runs.
- **"The setpoint moved."** Hand readings vary by a few tenths of a degree with floor, facing direction and friction.
- **"Standing still means it is balanced."** It once stood almost 5 minutes with the motors unpowered.
- **Set B looked best in simulation** but burst into 50 Hz shaking on the robot. The model leaves out whatever causes that.
- **Position hold was rejected on 2026-12-28** because it rocked more in simulation with the gains of that day. With
  today's gains it helped in simulation, and then on the robot.

- **The simulation's tilt filter ran too fast,** which made its tilt data about 10 ms too fresh. Found and fixed on
  2026-12-29. The position hold and current limit results here were redone with the fix. Older gain tables were not.

## Not known yet

- Real weight, centre-of-mass height, inertia, motor torque per amp and friction. The model uses wide guesses for all of them.
- What physically shakes at 22 Hz and at 50 Hz, and how much margin Set A has before the 50 Hz bursts start.
- How it behaves on ramps, carpet and bumps, or with wheel slip.
- When the robot is touched in a run. The logs cannot show hands, so some "recoveries" may include help.
