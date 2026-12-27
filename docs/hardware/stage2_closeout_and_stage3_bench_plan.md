# Stage 2B Verification Closeout & Stage 3 Bench Runbook

**Date:** 2026-12-26 (Rev 2 — incorporates independent Claude + ChatGPT audits)  
**Branch:** `work/safety-containment-20261226` (branched from `origin/main` at `845e086`)  
**Status:** Stage 2B containment fixes, real PC `.ino` simulation tests (**0/9 → 9/9**), `Adafruit_BNO08x 1.2.7` transport/timestamp patch, GUI resizable/authoritative-status upgrade, and CI updates are **complete**.  
**Safety Notice:** **Traction 10S battery remains ON HOLD / disconnected.** Software tests do **not** clear Johnny-5 for powered motion. **Re-run Arduino IDE Verify (`Ctrl+R`) once** before Stage 3 flashing to confirm the Teensy 4.1 build with the Stage 2B edits and patched `Adafruit_BNO08x 1.2.7`.

---

## 1. Stage 2B Verification Closeout

### 1.1 Commits on `work/safety-containment-20261226` (`origin/main..HEAD`)

| Commit | Summary |
|--------|---------|
| `1b25222` | `hw(teensy): move BNO085 INT pin from 16 to 20 (broken pin-16 screw latch)` |
| `7afd8bf` | `docs(hardware): add power/logic architecture and 2026-12-26 IMU/back-feed analysis` |
| `3778282` | `docs(hardware): finalize 2026-12-26 action plan, wiring diagram, and diag patch` |
| `102dbd7` | `docs(hardware): reconcile 068c6e2 link, record Run 173055 conditions, mark diag patch do-not-apply` |
| `d6f0a1c` | `fix(safety): add stop-before-diagnostics and authoritative tilt/fault latch` |
| `dbe4198` | `fix(imu): add independent gyro freshness, sample validation, and bounded recovery` |
| `d39e5c9` | `feat(diag): add passive post-stop IMU fault snapshot bounded for USB backpressure` |
| `2904afc` | `feat(comms): add nonblocking bounded parser, arm guard, link-loss and Jetson timeout` |
| `b4107b3` | `test(safety): add comprehensive host containment integration test suite` |
| `1350304` | `feat(gui): align tuning GUI and teensy_comms with Stage 2 containment protocol` |
| `2a3f902` | `docs(hardware): record Stage 2 verification closeout and Stage 3 bench runbook` |
| `6b52b2c` | `fix(gui): fix disarmed default, add on-screen fault/IMU_DIAG readout, update log header` |
| `7c614ac` | `fix(safety): Stage 2B containment fixes and PC .ino simulation test harness` |
| `b244afd` | `chore(patches): archive Adafruit_BNO08x 1.2.7 bounded-retry and i2chal timestamp patch` |
| `a4cbe31` | `feat(gui): add resizable split pane, responsive scaling, and authoritative Arm status` |

Preserved invariants: `main` and `backup/local-docs-20261226` remain at `11a600e`; `stash@{0}` untouched; `tuning_code/logs/` (494 files) + original `Adafruit_BNO08x` files backed up in `/home/aaron/Backups/johnny5_20261226_backup/`; `BNO085_INT_PIN = 20`; `IMU_DATA_TIMEOUT_MS = 100 ms`; `SETTINGS_MAGIC = 0xC45C4DF1`; `100 kHz` BusIO I2C clock baseline unchanged; `docs/hardware/imu_timeout_diag.patch` remains **DO NOT APPLY**.

---

### 1.2 What Independent Reviews Caught & Stage 2B Fixed

Running the **actual `teensy_balance_cascaded.ino`** in our new PC simulation harness (`tests/firmware/sim_ino/test_ino_simulation.cpp`) reproduced **9/9 defects (0/9 passed)** before fixing and verified **9/9 passed** after:

| Defect Caught (Claude / ChatGPT) | Stage 2B Fix | Verified |
|----------------------------------|--------------|----------|
| Loop-stall detector timed gap *between* passes | Start-to-start `prevLoopStartMs` **and** pre-dispatch `millis() - loopStartMs >= 50 ms` check | ✅ `test_in_loop_stall_trips_and_stops` |
| Partial `#VEL=0.` swallowed `#KILL` / `'o'`; `\0` allowed inside `#ARM` | Resync on every `'#'`, `100 ms` partial-frame timeout, reject control chars (`< 0x20`, `0x7F`), reset parser on `'!'` | ✅ `test_partial_frame_resync_and_timeout`, `test_embedded_null_and_control_char_rejected` |
| Short tilt excursion could escape 5 ms dispatch gate | Immediate `forceImmediateMotorStop(FAULT_TIPOVER)` on first `!angle_is_balanceable(roll)` while armed, before print | ✅ `test_short_tilt_excursion_before_5ms_dispatch` |
| `#ARM` while already armed reset ramp / showed fake `ARM REJECTED` | No-op when already armed; prints `Motor Output: ENABLED (already armed, #ARM ignored)` | ✅ `test_arm_while_already_armed_is_noop` |
| False boot fault (`millis() > 3000` + expected startup reset) | `setupDoneMs` anchor + skip `FAULT_IMU_RESET` for expected disarmed startup reset + boot `Motor Output: DISABLED` | ✅ `test_boot_clean_no_false_fault` |
| Stale `#VEL` survived disarm / accepted disarmed | Clear travel setpoints + `cmdTimeoutState` on stop/`#CLEAR`/`'!'`; ignore `#VEL` when disarmed | ✅ `test_stale_vel_setpoints_cleared_and_blocked_disarmed` |
| Total IMU loss mislabeled gyro-only; `IMU_DIAG:` lost `txL`/`txR` or dropped under TX full | `rvStillFlowing <= 25 ms` rule; capture `preTxL`/`preTxR` before stop; buffer pending `IMU_DIAG:` line for nonblocking flush | ✅ `test_total_vs_gyro_only_loss_and_imu_diag_buffer` |
| No authoritative arm state in `R:`; dangerous mode/EEPROM keys allowed while armed | Append `,Arm:0/1` to `R:` lines; GUI boots `UNKNOWN` and tracks authoritative `Arm:0/1`; block `d`, `v`, `g`, `k` while armed (keep live PID nudges working) | ✅ `test_r_line_arm_state_and_mode_keys_blocked_armed` |
| `Adafruit_BNO08x 1.2.7` infinite `shtp.c` write retry, zero `getProdIdOp` timeout, unpopulated `*t_us` | Patched installed library + tracked copy in `firmware/patches/bno08x_1.2.7_bounded_retry_and_ts.patch` | ✅ Patch applied & archived |
| Backwards sensor timestamps accepted; RV freshness cached at dispatch | Wrap-safe backwards timestamp rejection; recompute `imu_is_rv_fresh()` directly at motor dispatch; `!motorOutputEnabled` guard in ISR | ✅ `safety_containment_tests` |
| **VESC link loss disabled in default single-loop mode** (`BYPASS_VESC_FEEDBACK_WHEN_VEL_OFF = true`) | **Deferred — Stage 4 blocker** (both UARTs unplugged in Stage 3; must replace blocking 100 ms `VescUart::getVescValues()` with nonblocking independent L/R link monitor before 10S reconnects) | ⏳ Stage 4 |

> **Library patch warning:** Updating `Adafruit_BNO08x` via Arduino Library Manager overwrites `firmware/patches/bno08x_1.2.7_bounded_retry_and_ts.patch`. Re-apply inside `~/Arduino/libraries/Adafruit_BNO08x/` after any update: `patch -p1 < bno08x_1.2.7_bounded_retry_and_ts.patch`.

---

### 1.3 Test & Compile Summary

| Check | Result |
|-------|--------|
| `firmware_tests` (`test_balance_logic.c`) | **42/42 passed** |
| `safety_containment_tests` (`test_safety_containment.c`) | **10/10 passed** |
| `tilt_upright_repro_test` (`test_tilt_upright_repro.c`) | **1/1 passed** |
| `ino_simulation_tests` (real `.ino` compiled on PC) | **9/9 passed** *(was 0/9 before Stage 2B fixes)* |
| `g++ -std=gnu++17 -Wall -Wextra -Werror` & `gcc -std=c11 -Wall -Wextra -Werror` (`balance_state_logic.h`) | **0 warnings, 0 errors** |
| `python3 -m py_compile` (`teensy_comms.py`, `robot_tuning_gui.py`) | **OK** |
| `pytest tests/test_teensy_comms.py -v` | **21/21 passed** |
| Teensy 4.1 verify-compile (Arduino IDE 2.3.6, `Teensyduino 1.62.0`, `arm-none-eabi-g++ 15.2.1`) | Prior Stage 2 commit `1350304` compiled cleanly (`FLASH: 89,844 B`, `RAM1: 77,216 B`). **Re-verify `a4cbe31` / HEAD before flashing.** |

*(Note: `/etc/udev/rules.d/00-teensy.rules` is optional if Arduino IDE already flashes cleanly; recommended to prevent HalfKay bootloader permission errors.)*

---

### 1.4 Evidence Boundary & Two Parallel Investigations

| Category | Proven / Observed | NOT Proven |
|----------|-------------------|------------|
| **PC Simulation / Host-Tested** | Tilt-to-upright latch (incl. 1 ms excursion), in-loop 70 ms stall, partial-frame `#KILL` resync & timeout, `\0` rejection, clean boot without false fault, `#ARM`-while-armed no-op, stale `#VEL` clearing, `,Arm:0/1` telemetry, buffered `IMU_DIAG:`, gyro-only vs. total IMU loss label, mode/EEPROM key lockouts, GUI `UNKNOWN`→`Arm:0/1` & resizable split pane. | Live Teensy timing, `WireIMXRT` / I2C hardware recovery, real UART/VESC reception, or electrical root cause. |
| **Logged (2026-12-26)** | On-robot IMU timeouts with USB alive (`100355`, `104544`, `152606`, `154745`, `162009`, `162749`, `172115`, `172445`); `164653` logged-armed only at `MaxI=0` (weak current evidence); `173055` off-mount in hand (~167 s armed, 10S ON, wheels moved, `0` IMU timeouts, ended in USB `Errno 5` disconnect in `173030.log`). | Whether the initiating fault is mounting/harness/connector, power/ground, I2C transport, or motor EMI; whether `173030.log` USB disconnect was accidental or intentional. |
| **Not Yet Physically Measured** | — | Actual `SCL` clock (`100 kHz` expected) & rise times; `3Vo` LDO voltage; `VUSB` & `3.3 V` during drops; bidirectional UART injection current; real VESC phase current, watchdog readback, and torque decay time; prospective short-circuit current. |

Keep **two separate fault tracks** open until evidence converges:
- **Track A — IMU path:** mounting, harness/clamps, `INT`/`RST`, local `3.3 V`/`3Vo`, I2C transport, EMI.
- **Track B — USB / controller path:** micro-USB connector & strain relief, laptop USB supply, Teensy regulator, re-enumeration / `Errno 5`/`71`, UART back-feed, ground reference.

---

## 2. Stage 3 — Battery-Disconnected Low-Voltage Bench Runbook

### 2.1 Pre-Flight Guardrails
- [ ] **10S traction battery physically disconnected.**
- [ ] **Both motor UART cables disconnected** from Teensy `Serial1` (`0/1`) and `Serial2` (`7/8`) / FSESC.
- [ ] Re-run Arduino IDE **Verify (`Ctrl+R`)** on `teensy_balance_cascaded.ino` after Stage 2B + `Adafruit_BNO08x 1.2.7` patch.

### 2.2 Unpowered Inspection (10S OFF, USB Unplugged)
1. Photograph harness routing, IMU mount, Treedix `P16–P20` clamps, and USB strain relief before touching anything.
2. Inspect `P17` (`RST`), `P18` (`SDA`), `P19` (`SCL`), `P20` (`INT` — moved from broken `P16` screw latch), `3.3 V`, `GND`, and both harness ends.
3. Continuity flex-test every wire end-to-end: **acceptance target `< 1 Ω` with zero resistance jumps while flexing**.
4. Repair any visible defect and log exactly what changed.

### 2.3 Flash & USB-Only Containment Smoke Test (10S OFF, Both UARTs Disconnected)
*(With UARTs disconnected, "motors stopped" verifies **software authorization and attempted `setCurrent(0)`**, not physical wheel torque.)*

1. Upload `work/safety-containment-20261226` to Teensy 4.1 via Arduino IDE.
2. Launch `python3 tuning_code/robot_tuning_gui.py` (GUI supports draggable divider + `Wide Plot` / `50/50` / `Wide Controls` presets).
3. Verify each item and record the exact rejection reason code:
   - [ ] GUI starts **`UNKNOWN`**, switches cleanly to **`DISABLED`** (`Arm:0`) upon connect without needing `#CLEAR`.
   - [ ] Single `'o'` while disarmed prints `ARM REJECTED — single-key 'o' disabled for arming`.
   - [ ] `#ARM` with `|angleInput - angleSetpoint| > 1°` (relative to configured setpoint) is rejected with reason code logged.
   - [ ] `#ARM` upright & settled switches to **`ENABLED`** (`Arm:1`); clicking **`ARM (#ARM)`** again while armed stays `ENABLED` (no ramp reset, no `ARM REJECTED`).
   - [ ] Mode/EEPROM keys `d`, `v`, `g`, `k` are rejected while armed; `M`/`m` still adjusts `MaxI`.
   - [ ] Partial `#VEL=0.` followed immediately by `#KILL\n` stops and latches `DISABLED` (`Arm:0`).
   - [ ] `#ARM` while `KILL` latched is rejected (verify rejection first); `#CLEAR` upright clears latch and stays `DISABLED`.
   - [ ] `#ARM`, tilt past `25°` → `TIP-OVER LATCH`, return upright → stays `DISABLED` (no auto-resume); `#CLEAR` upright + `#ARM` recovers.
   - [ ] Optional forced loop-freeze check verifies `LOOP STALL` latches `DISABLED`.

### 2.4 Isolated Logic Baseline & One-Variable Trials (USB Power ON, 10S OFF, UARTs Disconnected)
- **Baseline:** 15 minutes stationary. **Stop and save log + `IMU_DIAG:` on the first anomaly.**
- **One-variable-at-a-time trials (`3 × 5 min` each):**
  1. Chassis tilt (within and beyond `25°`)
  2. Harness flex (one segment at a time)
  3. Individual connector wiggle (`P17–P20`, `3.3 V`/GND, STEMMA QT plug, micro-USB plug)
  4. **IMU mounted on robot (10S OFF, USB power ON)** — compares directly against `173055` off-mount (~167 s clean) vs. on-robot (~19 s fault)
  - *Never lift a live ground or power pin for fault injection.*
- **What results prove:** Three clean 5-minute trials show only that the fault rate is lower than roughly **1 per 5 minutes** for that stimulus. With both UARTs unplugged, a pass clears **only the Teensy + IMU + USB path** (not motor EMI or UART coupling).

#### Test Record Table (Copy per Trial — Matches Workbook Page 5)

| Run ID / Log | Condition (1 variable) | Duration | Fault? (Y/N + time) | `IMU_DIAG:` Snapshot | Operator Notes / Changes |
|--------------|------------------------|----------|---------------------|----------------------|--------------------------|
| `baseline-15m` | Stationary, USB-only, UARTs off | 15 min | | | |
| `tilt-1..3` | Chassis tilt | 3 × 5 min | | | |
| `flex-1..3` | Harness flex | 3 × 5 min | | | |
| `conn-1..3` | Connector wiggle | 3 × 5 min | | | |
| `mounted-10s-off-1..3` | IMU mounted, 10S OFF, USB ON | 3 × 5 min | | | |

### 2.5 Measure `SCL` Clock Baseline
- Measure actual `SCL` frequency (expected **`100 kHz`** because `Adafruit_BusIO::begin()` calls `Wire.begin()` after `Wire.setClock(400000)`) and rise time with an isolated / non-ground-loop setup before ever testing `400 kHz` post-init.

---

## 3. Stage 4 — Powered-Test Safety Review Gate (Required Before Any 10S Connection)

Do **not** reconnect 10S or spin wheels until a qualified reviewer signs off on:
1. **Nonblocking independent L/R VESC link monitor** (replacing blocking 100 ms `VescUart::getVescValues()` and removing the single-loop bypass).
2. **Battery path & protection:** exact FSESC model, firmware versions, COMM pinouts, branch fuses, prospective short-circuit fault current, conductor sizing, DC load-break switch rating (`Nilight 90015A` transient suitability), and coordinated DC main fuse (matching exact Littelfuse BF1 142 revision or Class T).
3. **Power domains & battery safety:** both UART power orders measured for **injection current** (not just rail voltage); per-cell LiPo monitoring; reviewed regenerative-energy path (`FSESC` max 60 V incl. spikes).
4. **Independent shutdown & timing:** hardware E-stop, physical wheel-clear restraint, actual VESC watchdog timeout/brake readback, and end-to-end torque-decay timing budget. *(Note: `195 ms` = `95 ms` stale window + `100 ms` watchdog applies only when two faults overlap — i.e., a stale sample window followed by a lost stop frame; for IMU loss alone, zero current is transmitted ~`100 ms` after the last valid sample.)*

---

## 4. Independent Review Notes
- Branch `work/safety-containment-20261226` is **local only** — remote AI reviewers cannot see updates until Aaron chooses to push it.
- `.github/workflows/ci.yml` now triggers on `'work/**'` and runs all 4 C/C++ CTest suites (`firmware_tests`, `safety_containment_tests`, `tilt_upright_repro_test`, `ino_simulation_tests`).
