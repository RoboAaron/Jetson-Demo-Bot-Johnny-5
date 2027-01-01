# Gemini review, 2026-12-29, checked against the code and logs

Gemini (in Antigravity) reviewed the repo at `1ef5776`, **before** the 2026-12-29 floor runs. Its text is at the
bottom, with only the tool trace removed and file links made relative. The table is Claude's check of each point.

## What we are doing with it

| Gemini's point | Check | Action |
|---|---|---|
| Raise the gyro from 100 to 200 Hz first | Agreed | Done and run on the robot: 200/s, no new errors, bus 32% busy. The shake stayed at 22-23 Hz, so gyro delay is probably not its main cause |
| Calculated gains must model motor friction and need an integral term (LQI, not plain LQR) | Agreed. The unpowered stand shows how much friction there is | Added to the plan for the gain calculation |
| The model must include sensor and command delays | Agreed. The "~10 ms" fusion delay is not sourced, so measure it from recordings | Added to the plan |
| Stagger the two wheel polls by 10 ms, or the speed filter gets uneven steps | The code would allow it, but it is not happening: in three floor recordings both wheels' readings changed in the same 2 ms sample at least 90% of the time, so the filter runs once per pair | None. Revisit if the replies ever separate |
| Overspeed now confirms in about 40 ms, so a hard catch could trip it | Correct. Both 2026-12-29 floor trips came as the robot tilted sideways by several degrees, which looks like a wheel lifted off the floor, not a catch | Keep 2 readings. Try 3 if it trips with both wheels down |
| Recorder is safe for the balance loop | Agreed on design: every recorded step was 2.0 ms apart. The "1-2 us" cost is an estimate, not measured | None |
| Lower Kd from 0.060 to 0.045 to 0.030 | **Out of date.** The robot rocks at about 0.9 Hz and needs more damping, not less | Replaced: wobble filter first, then raise Kd |
| Existing fixes "alone should cure" the rolling away and turning | **Did not hold.** Rolling away improved, but it still rocks and turns. Wheel match has not been tried yet | Continue the test order in the tuning roadmap |
| Do not pause floor tests to build the gain solver | Agreed | None |

Small corrections: the sign-mismatch warning appears 7 times in `robot_log_20261228_173023.txt`, not 6, and the
"15-30%" inertia change from the camera and metal rebuild is a guess until the parts are weighed.

---

## Original review

#### 1. Where We Are Now vs. Yesterday Afternoon

You made a **huge leap in engineering maturity** between yesterday afternoon (`276f445`) and today (`1ef5776` — 10 commits forward):

* **Yesterday afternoon (`15:30`):** We had just proven hardware reliability (`ADuM1201` UART isolation, `crc=0`), fixed the 180° IMU mount orientation, and uncovered the `~1.0°` garage slope (`±0.80°` lean swing in `153044.txt`). **However**, we were still blind to four things that surfaced in yesterday evening's logs (`160523`–`173023`):
  1. **The "5-minute unpowered stand" (`161245.txt`):** After 18 min armed, Johnny-5 stood for **almost 5 minutes with battery power cut** (`16:31:02–16:35:57`) held up purely by hub-motor cogging + tire contact patches. That proved "standing still" is a false pass, and exposed real `~3.5 deg/s` motor-driven buzz at rest (vs `0.04 deg/s` unpowered).
  2. **`VEL SIGN MISMATCH -> Avg forced to 0.0` was sabotaging floor recovery:** In `173023.txt`, whenever one wheel briefly reversed during a turn/rock, `avgVelocity` snapped to `0.0` mid-roll (6 times in 51 s!), blinding the velocity loop while the robot rolled `1.36 m`.
  3. **Slow sensor plumbing:** I2C was silently running at `100 kHz` (~80% bus busy) and VESC wheel speed was only polled at `10 Hz` per wheel.
  4. **Consistent `1.4–1.5×` L/R wheel speed asymmetry** (`172850`–`173023`) turning the robot in both directions.

* **Where the repo sits right now (`1ef5776`):**
  * **Already floor/bench-proven (`5a6fc69`):** Deadband slope-trim hold (stops throwing away `Ki_vel` on a slope), `2.0 m/s` per-wheel overspeed latch (`164700.txt`), and **`400 kHz` I2C** running clean on the floor with `0` errors (`199 Hz` RV / `100 Hz` gyro).
  * **Built & sim-tested, NOT YET FLASHED on the robot (`8a9139d` → `1ef5776`):**
    * **`50 Hz` per-wheel VESC polling** + removal of the harmful `VEL SIGN MISMATCH -> 0` zeroing.
    * **`WheelMatch` (`balance_state_logic.h`)** to learn and cancel the `1.4–1.5×` L/R wheel drag difference (`±0.4 A`).
    * **`500 Hz` RAM black-box recorder** ([fast_recorder.h](../../teensy_balance_cascaded/fast_recorder.h) + [fast_recording.py](../../tuning_code/fast_recording.py)) + automated run analyzer ([run_report.py](../../tuning_code/run_report.py)).
    * **ISR double-damping fix (`2dfeec7`)**, `VelLoop` saved in EEPROM, low-battery buzzer/ESP32 rumble (`1ef5776`), and clear roadmaps ([PROJECT_GOALS_AND_ROADMAP.md](../../docs/PROJECT_GOALS_AND_ROADMAP.md), [CONTROL_PLANS.md](../../docs/CONTROL_PLANS.md), [BALANCE_TUNING_ROADMAP.md](../../docs/delivery/4/BALANCE_TUNING_ROADMAP.md)).

---

#### 2. What I Think of Claude's 500 Hz + Model-Based ("Automated/Calculated") Tuning Plan

Claude's plan has two parts — **500 Hz instrumentation** and **model-fitted LQR gain calculation** — and it helps to grade them separately:

##### A. The 500 Hz Black-Box Recorder + Push-Test Rules: **10/10 — Keep 100% of This**
* **Architecturally rock-solid:** `recBuffer` (`320 KB` = 20 s @ 500 Hz) is placed in `DMAMEM` so fast `DTCM` RAM isn't touched, sampled *after* `runAngleControlISR()` (~1–2 µs struct copy), logs sensor sequence counters (`rv_seq`, `gyro_seq`, `left_seq`, `right_seq`) so zero-order-held duplicates aren't mistaken for fresh readings, keeps a 1 s post-trip tail, and **only uploads over USB while disarmed** (`Serial.availableForWrite() >= 4096`). Zero risk to the balance loop.
* **Solves a real blindness:** `20 Hz` serial logs cannot resolve `15–50 Hz` gyro-D motor buzz, `40 Hz` dither ripple, or `cmd_a` vs `meas_a` VESC tracking lag. Combined with [run_report.py](../../tuning_code/run_report.py) and the *"standing still doesn't count — judge pushes & gyro RMS"* rule, this stops wasted floor runs immediately.

##### B. Physical Measurement + System-ID → Calculated LQR Gains: **8.5/10 Direction, With 3 Real-World Physics Caveats**
Moving from manual knob-guessing to **measured mass/CG moment + 500 Hz push-response fitting → calculated gains** is the right long-term move, *especially* because adding the camera at the top of the `1.6 m` mast and rebuilding in metal/Lexan will change inertia by 15–30%+.

**However, pure textbook linear LQR will bite you on Johnny-5 unless the fitter explicitly models three nonlinearities we already saw in the logs:**

1. **Hub-motor stiction & tire contact-patch deadzone (`~0.4–0.55 A`):**
   * Linear LQR assumes `torque = Kt * current` down to `0.01 A`. A robot that can stand **unpowered for 5 minutes** has a massive static deadzone around zero. Without **integral action (`LQI` — LQR + slope/velocity integrator)** and calibrated breakaway/wheel-match compensation from the 500 Hz `cmd_a → vel_mps` data, linear LQR will either sag on your `1°` garage slope or limit-cycle across the stiction band.
2. **Multi-rate sensor delay must be in the discrete model (and bump gyro `100 → 200 Hz` first):**
   * The ISR runs at `500 Hz`, but `roll` arrives at `200 Hz` (+ ~10 ms BNO085 fusion delay), `gyro` is still **`100 Hz` (`10 ms` steps)**, motor UART dispatch is `200 Hz`, and wheel speed is `50 Hz`. If you fit/solve LQR ignoring those delays, it will pick a `Kd` (`K_thetadot`) that buzzes on 10 ms gyro steps — the exact `3.5 deg/s` shake in `161245.txt`.
   * **Recommendation:** Now that `400 kHz` I2C works, raise `GYRO_REPORT_INTERVAL_US` from **`100 Hz → 200 Hz`** *before* collecting the 500 Hz system-ID dataset (otherwise Nyquist is stuck at 50 Hz too).
3. **Two small code details to watch when you flash `1ef5776` today:**
   * **Unstaggered `50 Hz` VESC polls ([teensy_balance_cascaded.ino](../../teensy_balance_cascaded/teensy_balance_cascaded.ino#L974-L1052)):** `vescLeftPoll` and `vescRightPoll` both start at `t = 0`. If Left finishes parsing on `loop()` pass `t = 20 ms` and Right finishes 1–2 ms later on `t = 21 ms`, `dtS` for the shared EMA filter is `0.019 s` on the first reply and `0.001 s` on the second (`alpha` differs ~18×). It's benign because `avgVelocity` averages both latest speeds, but staggering Right's initial poll by `10 ms` (or updating the filter at fixed ticks) will keep `dtS` uniform at `10 ms`.
   * **`2.0 m/s` overspeed confirm window narrowed `200 ms → 40 ms`:** At `50 Hz` polling, `WHEEL_OVERSPEED_CONFIRM_SAMPLES = 2` is now `40 ms` instead of `200 ms`. Watch that a hard push catch doesn't nuisance-trip it; if it ever does, `3–4` samples (`60–80 ms`) at 50 Hz is safer.

---

#### Bottom-Line Recommendation for Today
**Don't pause floor testing to build the LQR solver first.** Flash `1ef5776` and run Claude's **Tests #2 → #7** in [BALANCE_TUNING_ROADMAP.md](../../docs/delivery/4/BALANCE_TUNING_ROADMAP.md#L62-L72) (`50 Hz` velocity loop without the sign-mismatch zeroing bug → `WheelMatch` → `Yaw Kp = 0.05` → `Kd` `0.060 → 0.045 → 0.030` buzz test). Those fixes alone should cure the rolling-away and turning from `173023.txt` **and** automatically generate your first real `fast_*.csv` 500 Hz push recordings so we can evaluate the exact plant fit on real data rather than theory.
