# Review prompt: wireless driving plan (2026-12-29)

**How to use it**

1. Run the 25 Hz floor test first, so its result can be filled in below.
2. Paste everything below the line into Gemini and ChatGPT, in separate chats. Do not show either one the other's answer.
3. Give both the same files. An assistant with access to the project folder can open these paths itself:
   - `docs/WIRELESS_DRIVING_PLAN.md`, `docs/STATUS_AND_GAME_PLAN.md`, `docs/CONTROL_PLANS.md`, `docs/PROJECT_GOALS_AND_ROADMAP.md`
   - `teensy_balance_cascaded/teensy_balance_cascaded.ino`, `teensy_balance_cascaded/balance_state_logic.h`
   - `tests/firmware/measured_robot/` (`robot_sim.cpp`, `check.py`, `models.json`), `esp32/ps3_bridge/`
   - `tuning_code/logs/`: `robot_log_20261229_194037.txt`, `fast_20261229_194202.csv` (shake filter off),
     `fast_20261229_194342.csv` (on, 40 Hz), and the log and recording from the 25 Hz test

---

You are a senior controls and embedded engineer with hands-on experience of two-wheeled balancing robots and wireless control.
Review my plan to drive my robot from a phone. **Your job is to find what would make it fall, run away or waste my time, not to
agree.** Another AI wrote the plan and the simulation, and it has been wrong before.

## Ground rules

- Separate what you verified in the files, what you calculated, and what you are guessing. Label each one.
- Quote the file and line, or the recording and time, for every claim about the code or data.
- If something you need is missing, say so and ask. Do not invent masses, motor constants or log values.
- Do not change any files. Give me analysis and small suggested diffs only.
- Rank by impact. If a part is fine, say so in one line and move on.
- No general PID tutorial, and no list of ten things to try. I am trying to get out of an endless test cycle.

## The robot, measured on 2026-12-29

- 8.85 kg in total. Balance moment 0.76 kg m, so the body's balance point is about 14 cm above the axle. Wheel radius 83 mm, track 28 cm.
- Motor strength about 0.27 N m per amp per wheel, calculated from a 2025 config for one motor. Pitch inertia is **not** settled: fits to
  recordings give roughly 0.4-0.7 kg m2 and change with frequency.
- Teensy 4.1, BNO085 at 200 Hz, 500 Hz angle loop and motor commands, 20 Hz position and speed loop, wheel speed at 50 Hz.
- Limits: 3 A per wheel, 1.5 deg of lean correction, 0.15 deg change per 50 ms, 2.0 m/s wheel cutoff. Every cutoff makes it fall.

## Where it stands

- Set C balances, holds heading and returns toward its spot after a gentle push. It rested 3-34 cm away over two runs.
- Without the shake filter, 500 Hz commands set off 53 Hz shaking at the 3 A limit. With a 40 Hz filter it did not appear in one run.
- The filter is now 25 Hz. First floor test (`robot_log_20261229_211933.txt`, not a clean run): no shaking or faults, but it rested up to 0.55 m from
  its spot. Twice it sat still for 40-51 s while the learned trim built up, then broke loose without a push and rolled past its spot.
  **Result after fixing that:** _TO FILL IN BEFORE SENDING._
- The new simulation reproduces which five cases shook and which stayed calm, but those cases were used to choose its settings. It rests about 0.5 m from
  its spot, worse than the robot, so position results from it are not trusted.

## Claims to challenge

1. Balancing is solid enough to start **bench** work on wireless control once the 25 Hz test passes.
2. A Wi-Fi web page from an ESP32 is a better first step than a Bluetooth app or the PS3 controller.
3. Losing the signal should ramp speed to 0 and keep balancing, not cut the motors.
4. Position hold with a moving target is good enough for 0.2 m/s, so a separate driving controller can wait.
5. 0.2 m/s with a 0.08 m/s2 ramp is safe at a 1.5 deg lean limit, and 0.5 m/s is not.
6. Moving the heading target, plus gyro turn-rate damping, is the right way to steer.
7. Fall protection and a true wireless stop can wait until after 0.2 m/s driving with a spotter, but not until after hard pushes.

## Questions

1. **Runaway:** list every way this design could keep driving after I let go or lose the phone. Which ones does the plan miss?
2. **Position hold while driving:** read `pos_hold_step()`. What happens to the target, the 1.5 m leash, the stored trim and friction when it starts,
   stops, reverses, or is held back by an obstacle?
3. **Lean budget:** after trim, slope and a push, how much of the 1.5 deg is left for driving? Give numbers. Should the lean limit change first?
4. **Steering:** what gain, damping and current share would you start with? Does turning need the compass removed first?
5. **Timing:** can reading `Serial7` disturb the 500 Hz loop? Check the actual loop code.
6. **Radio:** what goes wrong with phone Wi-Fi at a crowded trade show, and what is the simplest fix?
7. **Long term:** the goal is precise driving up to 3.6 m/s. What in this plan would have to be thrown away later?

## Answer in this format

1. **Decision for bench work (steps 1-3 of the plan):** GO, GO WITH CHANGES or NO-GO.
2. **Decision for floor driving at 0.2 m/s (step 6):** GO, GO WITH CHANGES or NO-GO, assuming steps 1-5 pass.
3. **Blockers only,** worst first: file and line or plan section, why it matters, and the smallest fix. Say "none" if so.
4. **Table of the seven claims:** agree, disagree or cannot tell, with evidence.
5. **Answers to the seven questions.**
6. **The one test you would add** before floor driving, with a pass/fail number.
7. **What you need from me** to be more certain.
