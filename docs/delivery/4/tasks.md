# Tasks for PBI 4: Rock-Solid Balancing (99%+ Reliability)

This document lists all tasks associated with PBI 4.

**Parent PBI**: [PBI 4: Rock-Solid Balancing](./prd.md)

## Task Summary

| Task ID | Name | Status | Description |
|---------|------|--------|-------------|
| 4-1 | [Implement Cascaded Velocity Control (Phase 1)](./4-1.md) | Review | Add velocity control loop to working single-loop balance controller, enabling controlled forward/backward movement. |
| 4-2 | [Fix Velocity Loop Sign and Deadband Issues](./4-2.md) | Review | Fix velocity PID sign (REVERSE mode), deadband mode thrashing, input clamping, and BNO085 reboot recovery. |
| 4-3 | [Optimize PID Tuning for Stability](./4-3.md) | Proposed | Systematically tune angle and velocity PID gains to achieve smooth, stable balance. |
| 4-4 | [Implement Sensor Fusion](./4-4.md) | Proposed | Add Kalman or complementary filter for optimal angle estimation from IMU data. |
| 4-5 | [Add Velocity Damping (Kd_vel)](./4-5.md) | Proposed | Add derivative term to velocity loop to eliminate chattering and improve stability. |
| 4-6 | [Comprehensive Testing and Validation](./4-6.md) | Proposed | Test across all scenarios (smooth floor, uneven surfaces, inclines, disturbances) to achieve 99%+ reliability. |
| 4-7 | [Balance Recovery — EEPROM Reset, Dither, Gain Logging](./4-7.md) | Done | Force source defaults via SETTINGS_MAGIC bump, replace piecewise stiction comp with zero-mean 40 Hz dither, and add per-second effective-gains line to the serial stream. |
| 4-8 | [PID State Reset on Safety Transitions + PID Logic Validation](./4-8.md) | InProgress | Fix PID re-arm state and ensure stale/lost IMU data immediately gates motor output before controlled recovery. |
| 4-9 | [Angle Loop — Gyro-Rate D-Term (Low-Lag Damping)](./4-9.md) | InProgress | Add gyro-based derivative for inner angle loop to cut filter lag on aggressive pushes; document axis/sign and avoid double D with `PID_v1`. |
| 4-10 | [Traction Surface Retune + Optional Plant ID](./4-10.md) | Proposed | Re-tune on non-cardboard floor; optional step-response logs for current vs wheel acceleration / authority limits. |
| 4-11 | [Tuning GUI — Performance and Responsiveness](./4-11.md) | InProgress | Fix multi-second GUI lag: coalesce telemetry display updates, throttle plots, and prevent serial read backlog. |
| 4-12 | [Tuning GUI — Device Selection and Fine Adjust UX](./4-12.md) | Review | Prefer Teensy/ACM over ttyS, fix Combobox popdown font, and move Fine Adjust out of Angle PID to a global control. |
| 4-E2E | [E2E CoS Test](./4-E2E.md) | Proposed | Holistic verification of all PBI 4 CoS (99%+ reliability across all test scenarios). |

**Roadmap (phases A–F)**: [Balance tuning roadmap](./BALANCE_TUNING_ROADMAP.md)

History:
- 2026-01-26: Task index created by AI_Agent based on current implementation status.
- 2026-04-16: 4-2 moved InProgress → Review (velocity sign/deadband/input-clamping + BNO085 reboot recovery complete). 4-7 added as InProgress for inner-loop EEPROM-gain-shadow + stiction-comp limit-cycle + log self-documentation fixes per expert evaluation of `tuning_code/logs/robot_log_20260415_222218.txt`.
- 2026-04-16: 4-7 moved InProgress → Done (all six requirements verified against field log `robot_log_20260416_223241.txt`). 4-8 added as InProgress for the `PID_v1.Initialize()` DC-bias latching bug discovered during 4-7 verification — stand-test screenshot showed `RollOut` pinned at `+maxCurrent` for > 10 minutes at near-zero error, traced to `outputSum = *myOutput` snapshot at every `MANUAL→AUTOMATIC` transition with `Ki=0, P_ON_E` making it a permanent DC bias.
- 2026-04-16: Added [BALANCE_TUNING_ROADMAP.md](./BALANCE_TUNING_ROADMAP.md) (phases A–F + CLI tuning procedure). Logged proposed tasks **4-9** (gyro-rate D-term), **4-10** (surface retune / plant ID), **4-11** (GUI performance). Compared field logs `robot_log_20260416_231027.txt` vs `robot_log_20260416_232745.txt` after operator applied `Setpt=-0.84`, `Filt=0.25`, `Kd=0.06` — latter shows shorter saturation bursts and calmer post-disturbance tail; see roadmap table.
- 2026-04-16: **4-8** InProgress → **Review** after field logs validated rearm fix; source defaults bumped (`SETTINGS_MAGIC=0xC45C4DF0`) to match proven gains `Kp=1.5,Kd=0.06,baseSetpoint=-0.84,Filt=0.25,maxCurrent=2.0` in firmware commit same day.
- 2026-08-04: Operator approved concurrent reopening of **4-8** (Review → InProgress) and start of **4-11** (Proposed → InProgress). Field log `robot_log_20260804_140923.txt` showed stale motor current after a 101 ms IMU timeout and progressive GUI receive lag from 20 Hz to ~13 Hz.
- 2026-08-11: Added **4-12** (Proposed) — Tuning GUI device ranking / Combobox popdown font / Fine Adjust placement after operator review; Teensy shows as `USB Serial` and was sorted after all `ttyS*` ports.
- 2026-08-11: **4-12** Proposed → InProgress (operator approved start).
- 2026-08-11: **4-12** InProgress → Review (device ranking + Fine Adjust UX implemented; ranking verified on host).
- 2026-08-11: **4-11** — headless A/B isolated firmware `loop()` stall (not DTR/GUI); IMU drain cap + non-blocking `wasReset()` recover; side effects documented in [4-11.md](./4-11.md) (incl. intentional deviation from [4-2](./4-2.md) settle delays).
- 2026-08-11: **4-11** Phase C + GUI log `robot_log_20260811_140849.txt` verify ~19.3 Hz; remain InProgress (5-min CoS / Help text). Recovery branch merged to `main`.
- 2026-08-16: **4-8** — per-read HINT gate + non-blocking IMU report recovery (no `enableIMUReports()` in `loop()`). Field confirm still pending.
- 2026-08-21: **4-8** — timeout no longer queues `enableReport`; re-enable only on `wasReset()` while HINT is high. **4-9** Proposed → InProgress (operator): gyro-rate D, `PID_v1` Kd forced 0.
