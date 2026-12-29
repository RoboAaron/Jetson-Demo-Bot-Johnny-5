# Review prompt for Gemini and ChatGPT (2026-12-29)

**How to use it:** paste everything below the line. Give each one the same files, in separate chats, and do not show either
one the other's answer until both have replied.

**Attach** (the logs are not on GitHub, and the GitHub branch may be behind this computer):

- `teensy_balance_cascaded/teensy_balance_cascaded.ino` and `teensy_balance_cascaded/balance_state_logic.h`
- `docs/STATUS_AND_GAME_PLAN.md`
- From `tuning_code/logs/`: `fast_20261229_154806.csv`, `fast_20261229_154905.csv` (Set A with heading hold),
  `fast_20261229_154151.csv` (Set B bursts), `fast_20261229_145439.csv` (notch on, then off)
- The position hold floor test: `robot_log_20261229_155749.txt` (whole run, 20 Hz) and `fast_20261229_160015.csv` (last 20 s,
  500 Hz). Add a line saying whether you touched the robot in that run other than the three pushes.

An assistant with access to this folder (such as Antigravity) can open those paths itself.

---

You are a senior controls engineer with hands-on experience of two-wheeled inverted-pendulum robots, hub motors and
embedded firmware. Review the control approach of my self-balancing robot. **Your job is to find what is wrong, not to
agree.** Another AI produced most of the analysis below, and it has been wrong several times. Check its claims against the
code and the recordings, and do not trust its simulation.

## Ground rules

- Separate what you verified in the files, what you calculated, and what you are guessing. Label each one.
- Quote the file and line, or the recording and time, for every claim about the code or data.
- If something you need is missing, say so and ask. Do not invent masses, motor constants or log values.
- Do not change any files. Give me analysis and small suggested diffs only.
- Rank by impact. If a part is fine, say so in one line and move on.
- No general PID tutorial, and no list of ten things to try. I am trying to get out of an endless test cycle.

## The robot

- Teensy 4.1. BNO085 fused tilt and gyro, both 200 Hz, over 400 kHz I2C. Firmware is one `.ino` plus a header.
- Two 6.5 in hoverboard hub motors (0.165 m diameter, 15 pole pairs, direct drive), hall sensors, each on a FSESC 6.7 in
  current-control mode over UART. Wheel speed and step count arrive at 50 Hz per wheel. One step is 5.76 mm. 10S LiPo.
- Wood frame with a carbon-fibre mast about 1.6 m high that can wiggle very slightly. Camera and lidar are off for now.
- Garage concrete, sloping about 1 deg (estimate) and probably uneven.
- **Never measured:** total weight, centre-of-mass height, inertia, torque per amp, friction. Weight is guessed at 12-16 kg.
- Goal: hold position and heading, drive at 0.5 m/s, then handle ramps up to 1:12, thresholds and carpet at trade shows.
  Later it is rebuilt in metal and Lexan with a camera and lidar on top.

## The controller

- **Angle loop, 500 Hz timer:** `current = 1.50 * (filtered tilt - setpoint) + 0.120 * notched gyro rate` (A, deg, deg/s,
  sign simplified). Tilt has a first-order filter (alpha 0.25 per 200 Hz reading). The notch is 22 Hz, Q 1, on the gyro term only.
  Current is limited to 3 A per wheel and sent at 200 Hz. A 0.08 A, 40 Hz dither is added.
- **Speed loop, 20 Hz (Set A, tested):** PI on average wheel speed, Kp 3.0 deg per m/s and Ki 0.60 deg/m. Its output is a
  lean correction limited to +/-1.5 deg and 0.15 deg per update. Speed is filtered at 40 ms and treated as 0 below 0.02 m/s.
- **Position hold (Set C, now in use, one 69 s floor run so far):** replaces that PI with
  `lean = 4.0 * (commanded speed - speed) - 1.0 * (distance from spot) + trim`, where `trim` integrates
  `-0.1 * distance`. It ignores 12 mm of error and stops integrating when saturated. See `pos_hold_step()`.
- **Heading hold:** 0.05 A per degree from the BNO085 heading (which uses the compass), added as a left/right difference and
  limited to 30% of the current limit. No rate damping.
- **Setpoint:** 0.80 deg. Hand balancing gave about 0.75 and 0.9 deg facing opposite ways on one spot.

## What we observed (floor runs, 2026-12-29)

| Change | Result |
|---|---|
| Kd 0.060, notch off | Rocked at about 0.9 Hz, -1.1 to 3.6 deg, and had to be caught |
| Gyro 100 to 200 Hz | A 22 Hz shake did not change frequency |
| Notch on, standing at Kd 0.060 | 22 Hz shake fell from 2.1 to 0.5 deg/s RMS in the same run |
| Set A: Kd 0.120, speed Kp 3, Ki 0.6 | Calm. Rolls 0.4-0.9 m after a light push. Peak command 2.76 A over 6 runs |
| Set B: Kp 2.0, Kd 0.150, speed Kp 4, Ki 1.0 | Bursts near 50 Hz, about 40 deg/s, hitting 3 A. Removed |
| Set A with heading hold | Heading swings of 10-23 deg. After a push it rolls 0.55-0.75 m, returns, and once overshot by 0.4 m |
| **Set C, three pushes in one run** | Rolled 0.81, 0.59 and 0.91 m from its spot, then came to rest **3, 29 and 5 cm** from it in 10-13 s. Peak 2.63 A in the 500 Hz recording |

- **In the Set C run it also got stuck short of its spot.** It crept 0.36 m backward after arming and sat there for 13 s, and
  it stopped 29 cm short after push 2. The wheels held still with up to about 0.8 A applied while the learned trim built up
  to 0.6-0.7 deg. Pushes 1 and 3 came while it was stuck like that, and each rolled it about 1.2 m in total.

- With no steering, the left wheel ran faster in earlier runs and the right wheel in later ones, on equal current commands.
- The wheels barely move until about 0.4-0.7 A. The robot once stood for almost 5 minutes with its motors unpowered.
- The logs do not show when I touched the robot. Some recoveries may include my hands.

## What the other AI concluded (challenge these)

1. The 22 Hz shake is a structural vibration fed by Kd, so a notch is the right fix.
2. Set A failed to hold position because position feedback was missing, not because of its gains.
3. Position hold passed its first floor test, so the gains are locked. The model predicted about 0.2 m from its spot (0.4 deg
   setpoint error), against 1.2 m for Set A. It under-predicted the roll after a push: 0.6 m against 0.8-0.9 m. The pushes were
   not measured.
4. The 3 A limit is not the bottleneck. Test slopes at 3 A first, then raise it to 4 A and 5 A for firmer pushes and ramps.
5. The changing left/right mismatch comes from friction and the floor, so heading hold is better than a learned correction.
6. The sticking is wheel friction. Leave it alone for now, then measure friction and compensate for it when we fit a model
   and calculate LQI gains. Do that before driving, not before the slope test.

**The model behind 3:** a planar pendulum on wheels with randomly drawn mass, inertia, motor strength, friction, delay
(10-38 ms) and setpoint error, keeping only draws that rocked at 0.7-1.2 Hz like the robot. It has no 22 Hz or 50 Hz
dynamics, no wheel slip and no left/right difference. It predicted Set B would be the best, and Set B was the one that shook. Its tilt
filter was also modelled about 10 ms too fast until today. The numbers in item 3 are from after that fix.

## Questions

1. **Stability margin:** from the code, work out the total delay from motion to motor current (sensor, filter, notch, 200 Hz
   sending, UART, controller). How much phase does each part cost at the crossover, at 22 Hz and at 50 Hz? How close is
   Set A to the 50 Hz bursts, and could the notch itself be contributing?
2. **The bursts:** use `fast_20261229_154151.csv` to say what starts and stops them. Is 50 Hz a real vibration, a control
   limit cycle, or an artifact of the 200 Hz data?
3. **Position hold:** check the signs, units, anti-windup, step counter handling and the interaction with friction. Is the
   sticking really friction? Did the trim stored while stuck make pushes 1 and 3 roll farther? What would you change
   **before** the slope test, if anything?
4. **Current limit:** do you agree with staying at 3 A for now? What evidence should trigger a raise, and how should wheel
   slip be detected with only these sensors?
5. **Architecture:** is this cascade the right long-term design, or should we go straight to one state-feedback law
   (tilt, tilt rate, position, speed, plus an integral)? What would you keep, and what would it really gain us?
6. **Identification:** what is the smallest set of measurements and recordings that would give a model worth trusting? The
   robot must stay near upright. Give the test procedure and how you would check the fit.
7. **Blind spots:** what are we not looking at that commonly breaks robots like this one?

## Answer in this format

1. **Verdict** in three sentences: is the approach sound, and what is the biggest risk?
2. **Table of the six conclusions:** agree, disagree or cannot tell, your evidence, and what would change your mind.
3. **Bugs or safety problems** in the code, worst first, with file and line. Say "none found" if so.
4. **Answers to the seven questions,** shortest first where possible.
5. **The next three actions only,** in order, each with a pass/fail result and what to do if it fails.
6. **What you need from me** to be more certain.
