# Stage 2B Verification Closeout & Stage 3 Bench Runbook

**Date:** 2026-12-26 (Rev 2 — incorporates independent Claude + ChatGPT audits)  
**Branch:** `work/safety-containment-20261226` (branched from `origin/main` at `845e086`)  
**Status:** Stage 2B containment fixes, real PC `.ino` simulation tests (**0/9 → 9/9**), `Adafruit_BNO08x 1.2.7` transport/timestamp patch, GUI resizable/authoritative-status upgrade, CI updates, and Arduino IDE Teensy 4.1 verify-compile (`3bb4637`) are **complete**.  
**Safety Notice:** **Traction 10S battery remains ON HOLD / disconnected.** Software tests do **not** clear Johnny-5 for powered motion.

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
| `3bb4637` | `fix(gui): preserve matplotlib resize callback and tighten sidebar button layout` |
| `75b032e` | `docs(hardware): update Stage 2B closeout, Stage 3 runbook, and CI workflow` |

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
| `safety_containment_tests` (`test_safety_containment.c`) | **11/11 passed** |
| `tilt_upright_repro_test` (`test_tilt_upright_repro.c`) | **1/1 passed** |
| `ino_simulation_tests` (real `.ino` compiled on PC) | **16/16 passed** *(was 0/9 before Stage 2B fixes)* |
| `g++ -std=gnu++17 -Wall -Wextra -Werror` & `gcc -std=c11 -Wall -Wextra -Werror` (`balance_state_logic.h`) | **0 warnings, 0 errors** |
| `python3 -m py_compile` (`teensy_comms.py`, `robot_tuning_gui.py`) | **OK** |
| `pytest tests/test_teensy_comms.py -v` | **21/21 passed** |
| Teensy 4.1 verify-compile (Arduino IDE 2.3.11, `Teensyduino 1.62.0`, `arm-none-eabi-g++ 15.2.1`) | **Stage 3B build compiled cleanly** (operator-confirmed Verify PASS; 0 errors). |

*(Note: `/etc/udev/rules.d/00-teensy.rules` is installed.)*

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

#### 2.2.1 Stage 3 Bench Findings & Harness Changes (2026-12-26 / 2026-12-27)
- Pre-disconnect photos captured; traction 10S battery disconnected; all 5 motor UART wires (`0`, `1`, `7`, `8`, UART-side `GND`) disconnected on the Teensy side; unpowered continuity flex-test passed (`< 1 Ω`, no jumps while flexing).
- **Before wire replacements:** USB-only dropout reproduced (`robot_log_20261226_232853.txt`, BNO085 LED turned off on flip; USB `[Errno 5]` in `gui_debug_20261226_233148.log` and `gui_debug_20261226_233715.log`). Wiggling the solid-core leads near the Teensy triggered dropouts on both `3.3 V` terminals.
- **After replacing the first 2 solid-core wires (`3.3 V`, `GND`):** Zero USB disconnects (`gui_debug_20261227_000533.log`, `gui_debug_20261227_000614.log`), while the silent `int=1` / `MaxLoopUs=67 µs` dropout with zero I2C stall still reproduced twice during motion (`robot_log_20261227_000535.txt`, `robot_log_20261227_000616.txt`).
- **After replacing the remaining 2 solid-core IMU wires (all 4 solid-core wires replaced; 0 solid-core wires remain on the robot — operator notes first swap was `3.3 V`/`GND`, second swap was likely `SDA`/`SCL` or `INT`):** `robot_log_20261227_002009.txt` ran `~330 s` (`00:20:09–00:25:39`, `0` faults) through `−25°` to `+97°` tilt/motion with **0 IMU timeouts, 0 spontaneous resets, and 0 USB errors**.

#### 2.2.2 Stage 3 Firmware Cleanups & Nonblocking VESC Link Monitor (Implemented, Host-Verified & Flash-Verified)
1. **Nonblocking independent L/R VESC link monitor (`serviceNonblockingVescLink()`):** Added CRC-16 (`vesc_crc16`), byte-by-byte short-frame parser (`VescRxParser`), ERPM decoder (`vesc_parse_get_values_erpm`), and time-based timeout (`motor_link_check_timeout`, `350 ms`) in `balance_state_logic.h`, active in **both** single-loop and cascaded modes (eliminating blocking 100 ms `VescUart::getVescValues()` waits). Uses plain `sendVescGetValuesRequest(bool isLeft)` (no templates, compatible with Arduino `ctags`). `REQUIRE_VESC_LINK_TO_ARM = false` during Stage 3 USB-only bench testing — **flip to `true` for Stage 4 once both UARTs are reconnected**.
2. **Double startup reset grace window (`imuSettledSinceBoot` + `startupResetGraceUntilMs = setupDoneMs + 3000 ms`):** Absorbs expected disarmed boot resets before the first full settle completes (including resets arriving in the same loop pass as initial RV/gyro packets, resolving the `robot_log_20261227_000606.txt:74-84` `reason=8` boot latch). Any reset while armed, after initial settle, or after 3 s still stops and latches `FAULT_IMU_RESET`. **Flash-verified (2026-12-27):** fresh-boot upright `#ARM` succeeded on Teensy 4.1 **without `#CLEAR`**.
3. **Truthful `IMU_DIAG:`:** Removed misleading `sda=0 scl=0` (`digitalRead(18/19)` always returns `0` on Teensy 4.1 `LPI2C1`/`ALT3`) and added `replayed=`, `invalid=`, and `i2cProbe=`.
4. **Disarmed single direct I2C probe on `int=1` timeout:** Strictly *after* `forceImmediateMotorStop()`, runs one bounded `bno08x.getSensorEvent()` when disarmed and `INT == HIGH` (`i2cProbe=1` if BNO085 still answers → open `INT` wire; `0` → silent/unpowered chip).
5. **Read-only `LPI2C1_MCCR0` boot print:** Guarded by `#if defined(__IMXRT1062__)`, logs configured post-init I2C clock rate (`100 kHz` vs `400 kHz`) without a scope or logic analyzer. **Flash-verified (2026-12-27):** `Post-init LPI2C1_MCCR0=0x1928373B` (`CLKLO=59 CLKHI=55`, `MCFGR1.PRESCALE(1)` ÷2 → **confirmed `100 kHz` Standard Mode** per `WireIMXRT.cpp:488-491`; analog rise time unmeasured).

#### 2.2.3 Stage 3B Containment Fixes (Addressing Independent Claude & ChatGPT Reviews of `264c56a`)
1. **256-byte UART RX buffers + per-poll parser reset:** `Serial1/2.addMemoryForRead(..., 256)` (79 B VESC replies exceeded Teensy 4.1's 64 B default FIFO) and `vesc_rx_init()` before each poll (eliminating ~22% false link loss on a 4-byte glitch).
2. **Timeout check BEFORE RX drain + pre-dispatch freshness check:** prevents a late reply after `>= 350 ms` from overwriting `last_rx_ms` and hiding a link gap.
3. **VESC fault-code parsing & blocking (`FAULT_VESC_REPORTED`):** parses `motor_a`, `vin_v`, and `fault` (`payload[53]`); latches both sides OFF while armed and blocks `#ARM`/`#CLEAR` while either VESC reports `fault != 0`.
4. **Deliberate `#CLEAR` link recovery (`motor_link_try_recover`):** clears latched link faults only when disarmed, both links answered within `< 350 ms`, and both report `fault == 0`; `#ARM` is still required.
5. **1 Hz `VESC:` streaming telemetry line:** logs `reqLink`, `L/R` status, age, `Vin`, `I`, and `F` while the GUI is streaming.
6. **Per-sample tip-over latch inside IMU drain loop:** checks `!angle_is_balanceable(roll)` on every queued RV sample so `27°` followed by `0°` in one drain pass still latches `FAULT_TIPOVER`.
7. **`#CLEAR` while armed rejected:** prints `#CLEAR REJECTED — disarm first` and keeps armed state unchanged.
8. **Persistent `probeEvt`, pre-probe capture, first-fault preservation, and `i2cAck=`:** `static sh2_SensorValue_t probeEvt;` (no dangling stack pointer), captures `int`/`rvAge`/`gyroAge` *before* probing, preserves the first pending `IMU_DIAG:` under backpressure, and runs a fast post-stop `Wire` address ACK check (`i2cAck=0/1`) armed or disarmed.
9. **Workflow reminder:** Close Arduino Serial Monitor whenever the GUI is connected (dual port access dropped ~120 rows around `14:00`).

### 2.3 Flash & USB-Only Containment Smoke Test (10S OFF, Both UARTs Disconnected)
*(With UARTs disconnected, "motors stopped" verifies **software authorization and attempted `setCurrent(0)`**, not physical wheel torque.)*

> **Current-build note (`3bb4637`):** A fresh boot can latch `FAULT_IMU_RESET` (`reason=8`) due to the double-startup-reset quirk in §2.2.2. Click **`CLEAR (Fault)`** (`#CLEAR`) once upright before attempting the first **`#ARM`**, and ignore `sda=0 scl=0` in `IMU_DIAG:`.

1. Upload `work/safety-containment-20261226` to Teensy 4.1 via Arduino IDE.
2. Launch `python3 tuning_code/robot_tuning_gui.py` (GUI supports draggable divider + `Wide Plot` / `50/50` / `Wide Controls` presets).
3. Verify each item and record the exact rejection reason code *(verified on Teensy 4.1 in `robot_log_20261227_002630.txt`, `robot_log_20261227_003704.txt`, and `gui_debug_20261227_003700.log` with 0 IMU dropouts, 0 spontaneous resets, and 0 USB errors)*:
   - [x] GUI starts **`UNKNOWN`**, switches to **`DISABLED`** (`Arm:0`) upon connect; fresh boot latched `FAULT_IMU_RESET` (`reason=8`, §2.2.2) — cleared with `#CLEAR` upright (`003704.txt:93, 113`; `#CLEAR` tilted at `29.74°` rejected in `002630.txt:382`).
   - [x] Single `'o'` while disarmed prints `ARM REJECTED — single-key 'o' disabled for arming` (`002630.txt:548`).
   - [ ] `#ARM` with `|angleInput - angleSetpoint| > 1°` (relative to configured setpoint) is rejected with reason code logged *(not separately captured without fault latch in `002630`/`003704`; covered by PC sim tests)*.
   - [x] `#ARM` upright & settled switches to **`ENABLED`** (`Arm:1`, `003704.txt:140, 2513, 2842`); `#DISARM` switches to `DISABLED` (`003704.txt:2928`). *(Re-clicking `#ARM` while already armed was not separately logged in `003704.txt`; covered by `ino_simulation_tests`.)*
   - [x] Mode/EEPROM keys `d`, `v`, `g`, `k` are rejected while armed (`003704.txt:1132, 1158, 1282, 1299`); `M`/`m` still adjusts `MaxI` (`003704.txt:1376, 1411`).
   - [x] Partial `#VEL=0.` followed immediately by `#KILL\n` stops and latches `DISABLED` (`Arm:0`, `003704.txt:2064, 2086`).
   - [x] `#ARM` while `KILL` latched is rejected (`reason=7`, `003704.txt:2323`); `#CLEAR` upright clears latch and stays `DISABLED` (`003704.txt:2485`).
   - [x] `#ARM`, tilt past `25°` → `TIP-OVER LATCH` (`003704.txt:2742`), return upright → stays `DISABLED` (`reason=6`, `003704.txt:2806`); `#CLEAR` upright + `#ARM` recovers (`003704.txt:2828, 2842`).
   - [ ] Optional forced loop-freeze check verifies `LOOP STALL` latches `DISABLED` *(skipped / optional)*.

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
| `baseline-15m` / `robot_log_20261227_004421.txt` | Stationary, USB-only, UARTs off | 16m 04s (`00:44:21–01:00:25`) | N (0 faults) | none | Peak `MaxLoopUs=5639 µs`; 0 USB errors during run (`gui_debug_20261227_004410.log` logged `[Errno 5]` at `01:00:41`, 16 s post-end — likely USB unplug) |
| `tilt-1` / `robot_log_20261227_130007.txt` | Chassis/IMU tilt (unmounted) | 5m 06s (`13:00:07–13:05:13`) | N (0 faults) | none | Unmounted hand-tilt; Peak `MaxLoopUs=14929 µs`; 0 USB errors (`gui_debug_20261227_125942.log`) |
| `flex-1` / `robot_log_20261227_130714.txt` | Harness flex (unmounted) | 4m 54s (`13:07:14–13:12:08`) | N (0 faults) | none | Unmounted harness flex; Peak `MaxLoopUs=6349 µs`; 0 solid-core wires remaining |
| `conn-1` / `robot_log_20261227_131320.txt` | Connector wiggle (unmounted) | 6m 49s (`13:13:20–13:20:09`) | N (0 faults) | none | Unmounted connector/terminal wiggle; Peak `MaxLoopUs=6346 µs` |
| `mounted-10s-off-1` / `robot_log_20261227_134012.txt` | IMU mounted (original under-chassis), 10S OFF, USB ON | 3m 07s (`13:40:12–13:43:19`) | N (0 faults) | none | Peak `MaxLoopUs=4895 µs`; ~10× longer than prior ~19 s on-robot failure |

### 2.5 Measure `SCL` Clock Baseline
- Measure actual `SCL` frequency (expected **`100 kHz`** because `Adafruit_BusIO::begin()` calls `Wire.begin()` after `Wire.setClock(400000)`) and rise time with an isolated / non-ground-loop setup before ever testing `400 kHz` post-init.
- **Register-verified on Teensy 4.1 (`f632f85`, 2026-12-27):** `Post-init LPI2C1_MCCR0=0x1928373B` (`DATAVD=25, SETHOLD=40, CLKHI=55, CLKLO=59`, `MCFGR1.PRESCALE(1)` ÷2) matches Teensyduino's exact **`100 kHz` Standard Mode** table in `WireIMXRT.cpp:488-491`. *(The boot print's quick `~206 kHz` estimate omitted the `÷2` prescaler.)* Analog rise time remains unmeasured until a scope/logic analyzer is available.

### 2.6 Rollback & Recovery Reference
- **Pre-Stage-3-cleanups / nonblocking-VESC snapshot:** commit `75b032e` on `work/safety-containment-20261226` (last flashed build verified in §2.3 & §2.4).
- **Pre-Stage-2 local docs snapshot:** `main` and `backup/local-docs-20261226` at `11a600e` (untouched).
- **Original remote baseline:** `origin/main` at `845e086`.
- **Full external backup (logs + git snapshots + original `Adafruit_BNO08x` files):** `/home/aaron/Backups/johnny5_20261226_backup/`.
- **Hardware change log:** All 4 solid-core IMU wires replaced (0 solid-core wires remain on robot); motor UARTs (`0`, `1`, `7`, `8`, UART-side `GND`) still disconnected on Teensy side; traction 10S disconnected.

---

## 3. Stage 4 — Powered-Test Safety Review Gate (Required Before Any 10S Connection)

Do **not** reconnect 10S or spin wheels until a qualified reviewer signs off on:
1. **Nonblocking independent L/R VESC link monitor** — implemented, host-verified, and flash-verified on USB-only bench (§2.2.2); **pending:** live L/R UART test and flipping `REQUIRE_VESC_LINK_TO_ARM = true` once both UARTs are reconnected.
2. **Battery path & protection:** exact FSESC model, firmware versions, COMM pinouts, branch fuses, prospective short-circuit fault current, conductor sizing, DC load-break switch rating (`Nilight 90015A` transient suitability), and coordinated DC main fuse (matching exact Littelfuse BF1 142 revision or Class T).
3. **Power domains & battery safety:** both UART power orders measured for **injection current** (not just rail voltage); per-cell LiPo monitoring; reviewed regenerative-energy path (`FSESC` max 60 V incl. spikes).
4. **Independent shutdown & timing:** hardware E-stop, physical wheel-clear restraint, actual VESC watchdog timeout/brake readback, and end-to-end torque-decay timing budget. *(Note: `195 ms` = `95 ms` stale window + `100 ms` watchdog applies only when two faults overlap — i.e., a stale sample window followed by a lost stop frame; for IMU loss alone, zero current is transmitted ~`100 ms` after the last valid sample.)*

### 3.1 Stage 4A Powered-Test Sequence (Wheels Raised, Restrained)
*(Updated with verified VESC v5.02 readback + ChatGPT `352fcf1` review fixes.)*

**Verified VESC Baseline (2026-12-27, FW NOT upgraded — Flipsky warning respected):**
- **Firmware / Hardware:** `Fw: v5.02, Hw: 60` (`VESC ID 49` local + `VESC ID 31` over CAN); `APP to Use: UART`.
- **TX idle logic levels (vs. FSESC `GND`, UARTs unplugged):** Left `TX` → Pin `0` = **`3.28 V`**; Right `TX` → Pin `7` = **`3.38 V`** (both in-spec `3.3 V` logic).
- **Watchdog (readback-verified both `49` & `31`):** `Timeout = 100 ms`, `Timeout Brake Current = 0.00 A`.
- **Current limits (readback-verified both `49` & `31`):** `Motor Current Max = 16.45 A` (`49`) / `15.92 A` (`31`), `Battery Current Max = 15.00 A`, `Battery Current Max Regen = -5.00 A`, `Slow ABS Current Limit = False`.
- **Stage 4A Step 1 firmware locks (monitor-only):** `REQUIRE_VESC_LINK_TO_ARM = true`, `ALLOW_MOTOR_OUTPUT = false` (forces `0.0 A` unconditionally), `BENCH_HARD_CURRENT_CEILING_A = 0.5f` (enforced at final dispatch, EEPROM load, and `'M'` rejected while armed), nonfinite command latches fault, transactional `#CLEAR` freshness check.
- **Controller datasheet:** Confirmed **Flipsky Dual Mini FSESC6.7** (`docs/hardware/Dual_Mini_FSESC6.7_datasheet.pdf`); `2.COMM`/`7.COMM` = `ADC3 | ADC2 | TX/SCL | RX/SDA | ADC1 | GND | 3.3V | 5V`. Multimeter-verified (2026-12-28): true 10S pack = `38.1 V` (Left `38.1 V` accurate, Right `37.0 V` ~1.1 V ADC offset); Pin 1 (`5V`) = `4.94 V` (depinned along with `ADC1`/`ADC2`); Pin 2 (`3.3V`) = `3.28 V` on both halves; Pin 3 (`GND`, White).
- **UART Isolation installed (2026-12-28):** `2× ADuM1201ARZ` with 4-pin JST-XH connectors (Side 1 Teensy: `VDD1=3.3V Red`, `VOA=0/7 Green`, `VIB=1/8 Orange`, `GND1=G Black`; Side 2 FSESC: `VDD2=3.28V Red`, `VIA=TX Teal`, `VOB=RX Orange`, `GND2=GND White`; verified open circuit between Teensy `G` and FSESC `GND`/10S `(-)`).

1. **Hardware prep:** Wheels physically raised and restrained; per-cell LiPo voltage checked; reachable main fuse / disconnect / E-stop; IMU mounted in original under-chassis location; close Arduino Serial Monitor before opening GUI.
2. **Flash monitor-only build & verify `reason=9` (UARTs still OFF):** Compile/upload Stage 4A Step 1 build (`REQUIRE_VESC_LINK_TO_ARM = true`, `ALLOW_MOTOR_OUTPUT = false`). Confirm `#ARM` rejects with `reason=9` while UARTs are unplugged. **— Verified on Teensy 4.1 (2026-12-27).**
3. **De-energized UART reconnect:** With **10S OFF** and VESC LEDs dark, reconnect both motor UART harnesses (`Serial1` `0/1`, `Serial2` `7/8`, `GND` — add `1 kΩ–2.2 kΩ` series resistors when available).
4. **Strict power order (until series resistors/diodes installed):** **Teensy USB ON *before* 10S ON; 10S OFF (wait for wheels stopped + VESC LEDs dark) *before* Teensy USB OFF.**
5. **Step 1 — Monitor-only disarmed link baseline (5 min, `Arm:0`) — PASSED (2026-12-27):** Turn 10S ON with Teensy already powered; confirm 1 Hz `VESC:` shows `L=OK`, `R=OK`, `F=0` on both sides, fresh ages, and plausible `V`/`I`, with `0` IMU timeouts and `0` spontaneous resets.
   - `tuning_code/logs/robot_log_20261227_151414.txt` (`15:14:14–15:20:05`, `5m 51s` total, `5m 30s` continuous 10S ON): `L=OK` `330/330` (`age 0–102 ms`, `V=37.9–38.3 V`, `I=0.00 A`, `F=0`), `R=OK` `330/330` (`age 0–100 ms`, `V=36.9–37.2 V`, `I=0.00 A`, `F=0`), `6985` `R:` rows (`Arm:0`), peak `MaxLoopUs=6016 µs`, `0` IMU timeouts/resets, `0` USB errors (`gui_debug_20261227_151405.log`). *(Note: GUI disconnected before 10S was turned off at end of run.)*
   - `tuning_code/logs/robot_log_20261227_152054.txt` (`15:20:54–15:21:07`, `13 s` 10S power-cycle check): confirmed `L=LOST` / `R=LOST` stayed latched across 10S OFF→ON→OFF until explicit `#CLEAR`, captured cap discharge (`R` `F=2` `UNDER_VOLTAGE`), peak `MaxLoopUs=4861 µs`, `0` IMU faults.
6. **Step 2 (`0.5 A` & `1.0 A`) — PASSED (2026-12-28):** Only after Step 1 passes, flip `ALLOW_MOTOR_OUTPUT = true`, verify wheel direction & L/R mapping, `#ARM`, `#DISARM`, `#KILL` + `#CLEAR`, and Teensy program-button watchdog test (both VESCs stop on their own within `~100 ms`). *(Do NOT pull a live UART plug during initial armed testing — lifts ground.)*
   - Pre-isolator diagnosis: `0.0 A` armed stayed `L=OK R=OK` (`robot_log_20261227_153105.txt`), while `0.5 A` armed failed in `0.37–2.42 s` (`152702`, `153105`, `164129`, `164204`, and before-isolator `VESC_DIAG:` baseline `robot_log_20261228_090150.txt`).
   - Post-`ADuM1201` `0.5 A` (`robot_log_20261228_122209.txt` + `122246.txt`): `30.9 s` continuous armed (`L=0.39 A`, `R=0.38 A`), `749/749` frames (`58,422 B`), `crc=0 len=0 rst=0`, `0` IMU faults.
   - Post-`ADuM1201` `1.0 A` Test A (`BENCH_HARD_CURRENT_CEILING_A = 5.0f`, `robot_log_20261228_122741.txt`): ~65 s armed (`L=0.99 A`, `R=0.94 A`), `1,091/1,091` frames each (`85,098 B` each), `crc=0 len=0 rst=0`, wheel direction/L-R + `#KILL`/`reason=7`/`#CLEAR`/`#ARM`/`#DISARM` verified, `0` IMU faults.
   - Test B (Teensy Program-button 100 ms watchdog stop at `1.0 A`): operator-verified PASS.
7. **Step 3 (`2.0 A` Endurance) — PASSED (2026-12-28):** Only after Step 2 passes, raise `BENCH_HARD_CURRENT_CEILING_A` and run comparing mounted IMU stability vs. prior ~19 s dropout. **Stop immediately on any timeout/reset** and save the full log including `IMU_DIAG:` (`i2cAck=`, `i2cProbe=`, `replayed=`, `invalid=`).
   - `robot_log_20261228_123052.txt` + `123515.txt`: `~3m 45s` continuously armed at `MaxI = 2.0 A` (`L: -1.98..+2.03 A`, `R: -1.93..+2.02 A`), **`2,861 / 2,861` valid frames each (`223,158 B` each = `446,316 B` / `5,722` frames total), `crc=0`, `len=0`, `rst=0`**, peak `MaxLoopUs = 5547 µs`, `0` IMU timeouts/resets, `0` VESC link losses, `0` USB errors.

---

## 4. Independent Review Notes
- Branch `work/safety-containment-20261226` was pushed to `origin` at `352fcf1`; local commits ahead of `origin` (`3fa84df` and the Stage 4A `ADuM1201` / `VESC_DIAG:` PASS commit) are pending explicit push approval.
- `.github/workflows/ci.yml` now triggers on `'work/**'` and runs all 4 C/C++ CTest suites (`firmware_tests`, `safety_containment_tests`, `tilt_upright_repro_test`, `ino_simulation_tests`).
