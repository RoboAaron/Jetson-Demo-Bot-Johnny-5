# Balance tuning roadmap (PBI 4)

**Parent**: [PBI 4 tasks](./tasks.md)  
**Purpose**: Single reference for the phased path from “first inner loop works” to driveable robot, plus the CLI-first tuning procedure used in the field.  
**Source**: Session guidance after `robot_log_20260416_231027.txt` (pre–setpoint/Kd/Filt change) and validation in `robot_log_20260416_232745.txt` (post-change).

---

## Rules for every tuning run (added 2026-12-28)

These come from `robot_log_20261228_161245.txt`. The robot stood still for over 15 minutes, then **stood for
almost 5 more minutes after the battery was cut**, creeping from 0.64 deg to 0 deg before it tipped. Motor drag
and the tires' contact patches were probably holding it up, so the still time said little about the controller.

1. **Standing still is not a pass.** Judge a change by how it catches pushes, rolls, stops and handles a slope.
2. **Measure the buzz.** Record gyro RMS while still. That run was 3.7 deg/s with motors on and 0.04 deg/s with
   them off, so the shaking was real motion caused by the motors, not sensor noise.
3. **Use the lowest Kd that still catches a push cleanly.** Kd caused most of the pulsing at rest (about 0.22 A RMS,
   against 0.06 A for dither and 0.04 A for Kp). Late gyro data can make more Kd shake the robot, not calm it.
4. **Change one thing per run,** with hands off and a slack cable. Note every touch. Disarm before changing gains.
5. **A still hold does not pinpoint the balance angle.** Friction can hold the robot across a range of angles.
   Check that it settles at the same angle after gentle pushes from both sides, at two headings 180 deg apart.
6. **Do not read shake frequency from the 20 Hz log.** It is too slow. Use the 500 Hz recording.
7. **Do not cut motor output at rest to stop the buzz.** The unpowered robot was slowly falling. Any softening of
   Kd or dither near standstill must fade in and out smoothly.

### Standard comparison run

Use the same floor spot, heading and battery level for each setting:

1. Settle for 15 s, then hold still for 30 s. Record gyro RMS and `RollOut` RMS.
2. Give one gentle push each way, 15 s apart. Record peak lean, distance rolled, settling time and rebounds.
3. Reject any setting that needs a hand, hits `maxCurrent` repeatedly or rocks more than twice.
4. Of the settings that pass, keep the one with the lowest gyro RMS.

### Recording and reporting a run

- **500 Hz recording:** automatic whenever the motors are armed. It keeps the newest 20 s, stops 1 s after a disarm or
  trip, and the GUI then saves it as `tuning_code/logs/fast_*.csv`. For a longer run, press `Keep last 20 s` right after
  the moment you care about. It saves by itself when you disarm. Wait for `saved` before arming again: a run started
  during a save is not recorded, and the GUI says so. `Save` downloads the last recording again.
- **What it can show:** tilt updates 200 times a second, the gyro 100, and each wheel about 50. The file counts new
  readings, so repeated values are not mistaken for data. With a 100 Hz gyro, shaking faster than 50 Hz cannot be seen.
- **Run report:** `python3 tuning_code/run_report.py` summarizes the newest log. Add `--last 3`, or parts of file names
  such as `172944 173023`, to compare runs. It also reads `fast_*.csv` files. Shake is measured over the longest still
  stretch. In `161245` it ranged from 0.5 to 3.9 deg/s between stretches on the same gains, so compare several runs.

### Firmware changes made 2026-12-28, not yet run on the robot

- **Damping is applied once per control step.** A step landing a few microseconds early used to subtract the Kd part
  twice. The logs show little or no sign of it, so it does not explain the shaking or rolling.
- **`k` now also saves whether the velocity loop is on.** Gains saved earlier still load, with the loop off. Turn it on
  once and press `k`. Arming with it off prints `ARMED WITH VELOCITY LOOP OFF`.
- **Low battery:** a warning every 10 s after 2 s below 35.5 V, and arming is refused below 34.5 V. It never cuts the
  motors. It uses the lower of the two controllers' readings, because each controller limits power from its own
  reading (the saved configs start at 34 V). The right one reads about 1.1 V below a multimeter, so it acts first.
- **GUI:** closing or disconnecting while armed asks first, because neither one disarms the robot.
- **Removed `Min Current` and `VEL_SCALE`.** Neither affected the motors.
- **`YawErr` in the logs** now wraps at +/-180 deg. Older logs can show a false jump of 360 deg.

Apart from the saved velocity loop setting, 480,000 simulated control steps gave motor commands identical to the
previous firmware.

### Next tests, in order

| # | Test | Change only | Decides |
|---|---|---|---|
| 1 | IMU bus speed | Done 2026-12-28 | 400 kHz ran with 0 errors on the floor and is now the startup speed |
| 2 | Velocity loop (turn on, then `k`) | 50 Hz wheel feedback, wheel match off | Whether it stops a roll on its own. Raise Vel Kp only if it does not |
| 3 | Wheel match | GUI `Toggle (9)`, yaw off | Whether it learns the drag difference and stops the turning |
| 4 | Heading hold | Yaw Kp 0.05, then up | Whether it holds a heading. Disarm if the spin speeds up |
| 5 | Damping | Kd 0.060, 0.045, 0.030 | Lowest Kd that still catches a push |
| 6 | Dither | GUI `Toggle (7)` | Whether dither starts the buzz or helps the robot start moving |
| 7 | Slope trim | Heading: uphill, then downhill | Whether the velocity loop learns the full lean |

**Why the order changed:** in `robot_log_20261228_172850` to `173023` the left wheel ran about 1.4 times faster than
the right in both directions on the same command, and the robot rolled away even with the velocity loop on.

**Wheel match:** the robot learns how much more current the draggier wheel needs, then moves up to 0.5 A from one
wheel to the other. The total balancing current is unchanged. It learns only while armed, rolling with both wheels in
the same direction at 0.05-0.8 m/s, and with yaw off. Holding or steering the robot by hand teaches it the wrong value.
It is off until chosen. To keep a value, disarm and press `k`, which also saves the current gains. After a rebuild,
press `Forget (5)` and let it learn again. A learned value stuck at 0.4 A means the drag needs a mechanical fix.
Watch the once-a-second `WHEELS:` line.

**Bus speed test:** stream for 2 minutes at 100 kHz with the robot still, then switch to 400 kHz and repeat.
Compare the `I2C:` lines. `rv` should stay near 200 and `gyro` near 100, `busy` should fall sharply, `step` should
not grow, and `bad`, `resets` and `timeouts` should stay 0. Gently move the cable while watching. Then repeat with
the wheels raised and motors running, because motor noise is the real test. I2C has no checksum, so a rise in
`step` or `empty` counts as a failure even if nothing trips. The bus starts at 400 kHz at every power-up.

---

## CLI-first tuning procedure (inner angle loop)

Use the tuning GUI or serial commands so every run is captured in logs with `GAINS:` lines.

1. **Setpoint = CG** — Adjust angle setpoint until quiet-hold mean `RollOut` is near zero (within ±0.05 A over ~5 s). P-only with `Ki=0` cannot remove static lean without matching the mechanical balance angle. Confirm with rule 5 above, because friction can hide an error.
2. **Filter alpha** — Increase `angleFilterAlpha` (e.g. 0.15 → 0.25) to reduce `AI` lag vs raw `R` during pushes; watch for motor chatter. If `|AI−R|` stays large during transients, consider 0.30, then back off if noisy.
3. **D gain** — Raise `Kd` in steps (e.g. 0.03 → 0.06) for damping on disturbances, and stop at the lowest value that passes the standard comparison run. If recovery still pegs `±maxCurrent`, next lever is gyro-rate D (Phase B), not only higher `Kd` on filtered angle.
4. **Kp** — After steps 1–3, increase `Kp` in small steps until mild oscillation at rest, then back off ~30%.
5. **`maxCurrent`** — Keep limited on low-traction surfaces (cardboard). Re-tune on the real floor before raising authority.

**Log diagnostics** (from stream fields):

- Quiet hold: mean `RollOut` vs zero; `Err` vs `RollOut` should match `Kp·Err` when rate is small.
- Transient: `|AI−R|` during fast rolls (filter lag).
- Recovery: time spent at `|RollOut| = maxCurrent`; peak `|R|` and whether oscillation decays.

---

## Phase A — Quiet balance + mild disturbance recovery

**Goal**: Recover from a ±1.5° impulse in both directions without sustained saturation, then hold within ±0.3° of setpoint for 30 s with low gyro RMS. The hold alone does not count, because the unpowered robot can also do it.

**Knobs**: `Kp`, `Kd`, `angleFilterAlpha`, `baseSetpoint`, dither amplitude/frequency, `maxCurrent`.

**Related tasks**: [4-3](./4-3.md) (systematic tuning), [4-8](./4-8.md) (PID state reset; complete verification when bench criteria met).

---

## Phase B — Gyro-rate derivative on the angle loop

**Goal**: Use BNO085 calibrated gyro rate for damping instead of (or in addition to) `PID_v1`’s derivative on lag-filtered angle.

**Why**: Filtered `dAI/dt` lags under aggressive pushes; gyro gives high-rate, low-lag tilt rate for the same job.

**Related task**: [4-9](./4-9.md).

---

## Phase C — Floor / traction transition and plant ID

**Goal**: Re-tune on non-cardboard surface; optional log of commanded current vs wheel acceleration for a simple force map.

**Related task**: [4-10](./4-10.md).

---

## Phase D — Velocity outer loop (drift / position box)

**Goal**: Keep the robot in a position box at rest; step velocity commands without excessive lean.

**Related tasks**: [4-1](./4-1.md), [4-2](./4-2.md), [4-5](./4-5.md).

---

## Phase E — Yaw and drive UX

**Goal**: Enable yaw PID when inner loop is solid; map GUI or RC to `velocitySetpoint` / `yawSetpoint`.

**Related tasks**: yaw portions of [4-3](./4-3.md), [4-6](./4-6.md).

---

## Phase F (stretch) — Full state feedback / observer

**Goal**: LQR or observer-based control once states `[θ, θ̇, x, ẋ]` are trustworthy.

**Related tasks**: [4-4](./4-4.md), broader [4-6](./4-6.md).

---

## Field log references

| Log | Notes |
|-----|--------|
| `tuning_code/logs/robot_log_20260416_231027.txt` | `Kp=1.5`, `Kd=0.03`, `Filt=0.15`, `Setpt=-0.70`; strong quiet hold but large filter lag on push; long ±`maxCurrent` oscillation. |
| `tuning_code/logs/robot_log_20260416_232745.txt` | `Kp=1.5`, `Kd=0.06`, `Filt=0.25`, `Setpt=-0.84`; improved authority use and faster settling after disturbance (see task index History). |
| `tuning_code/logs/robot_log_20261228_161245.txt` | `Kp=1.5`, `Kd=0.06`, `Filt=0.25`, `Setpt=0.78`, velocity loop on. Still for 15+ min with gyro RMS 3.7 deg/s; stood unpowered 16:31:02 to 16:35:57, then tipped. Source of the rules above. |

---

## Tooling / ops backlog (non-control)

| Item | Task |
|------|------|
| Tuning GUI lag (plot history, redraw cost) | [4-11](./4-11.md) |
| Tuning GUI device list + Fine Adjust UX | [4-12](./4-12.md) |

---

## Revision history

- 2026-04-16: Initial roadmap from balance tuning session; proposed tasks 4-9–4-11 added to [tasks.md](./tasks.md).
- 2026-04-16: Firmware `SETTINGS_MAGIC = 0xC45C4DF0` forces source defaults aligned with `robot_log_20260416_232745.txt` (`Kp=1.5`, `Kd=0.06`, `Setpt=-0.84`, `Filt=0.25`, `maxCurrent=2`).
- 2026-08-11: Added task [4-12](./4-12.md) for device dropdown ranking/font and Fine Adjust placement.
- 2026-12-28: Reordered the next tests after the floor push runs; added wheel match and 50 Hz wheel feedback.
- 2026-12-28: Added run rules, a standard comparison run and the next tests, based on `robot_log_20261228_161245.txt`. Phase A no longer passes on standing still alone.
