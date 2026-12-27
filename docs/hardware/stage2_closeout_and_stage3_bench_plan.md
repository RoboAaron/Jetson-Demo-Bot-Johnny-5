# Stage 2 Verification Closeout & Stage 3 Bench Runbook

**Date:** 2026-12-26  
**Branch:** `work/safety-containment-20261226` (branched from `origin/main` at `845e086`)  
**Status:** Software containment, host tests, GUI alignment, and Teensy 4.1 verify-compile are **complete**.  
**Safety Notice:** **Traction 10S battery remains ON HOLD / disconnected.** Software tests and compilation checks do **not** clear Johnny-5 for powered motion.

---

## 1. Stage 2 Verification Closeout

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

Preserved invariants: `main` and `backup/local-docs-20261226` remain at `11a600e`; `stash@{0}` (`WIP on jetson-setup: 9024aa7`) untouched; `tuning_code/logs/` (494 files) backed up with verified SHA-256 checksums to `/home/aaron/Backups/johnny5_20261226_backup/`; `IMU_DATA_TIMEOUT_MS` kept at `100 ms`; I2C `100 kHz` BusIO baseline unchanged; `docs/hardware/imu_timeout_diag.patch` remains **DO NOT APPLY**.

**Key changed files (`15 files, +12325 / -138`):**
- Firmware: `teensy_balance_cascaded/balance_state_logic.h`, `teensy_balance_cascaded/teensy_balance_cascaded.ino`
- Host C tests: `tests/firmware/CMakeLists.txt`, `tests/firmware/test_safety_containment.c`, `tests/firmware/test_tilt_upright_repro.c`
- GUI / comms & Python tests: `tuning_code/teensy_comms.py`, `tuning_code/robot_tuning_gui.py`, `tests/test_teensy_comms.py`
- Hardware docs & diagrams: `docs/hardware/{power_and_logic_architecture.md,troubleshooting_20261226_imu_backfeed_emi.md,imu_drive_interference.md,recovery_wiring_guide.md,imu_timeout_diag.patch,current_wiring_diagram.png,current_wiring_diagram.svg}`

---

### 1.2 Tilt-to-Upright Failure Trace: Before vs. After

**Before — `origin/main` (`845e086`, exit code `1`):**
```text
t_ms |  roll | armed | cutoff | allow |   tx_L |   tx_R | event
-----+-------+-------+--------+-------+--------+--------+------------------------------
1000 |   0.0 |     1 |      0 |     1 |  +0.00 |  +0.00 | press 'o' -> ARM_OK (ramp 0%)
1800 |   0.2 |     1 |      0 |     1 |  +1.20 |  +1.20 | armed, ramp complete
1810 |  26.0 |     1 |      1 |     0 |  +0.00 |  +0.00 | tilt >= 25 deg (cutoff)
1820 |   0.5 |     1 |      0 |     1 |  +1.20 |  +1.20 | upright, NO new 'o' command
```

**Before — unmerged failsafe branch (`54470fa`, exit code `1`):**
```text
t_ms |  roll | armed | cutoff | tip_latch | allow |   tx_L |   tx_R | event
-----+-------+-------+--------+-----------+-------+--------+--------+------------------------------
1000 |   0.0 |     1 |      0 |         0 |     1 |  +0.00 |  +0.00 | press 'o' -> ARM_OK (ramp 0%)
1800 |   0.2 |     1 |      0 |         0 |     1 |  +1.20 |  +1.20 | armed, ramp complete
1810 |  26.0 |     1 |      1 |         1 |     0 |  +0.00 |  +0.00 | tilt >= 25 deg (latch=FIRED)
1820 |   0.5 |     1 |      0 |         1 |     1 |  +1.20 |  +1.20 | upright, NO new 'o' command
```

**After — `work/safety-containment-20261226` (exit code `0`):**
```text
t_ms |  roll | armed | cutoff | tip_latch | allow |   tx_L |   tx_R | event
-----+-------+-------+--------+-----------+-------+--------+--------+------------------------------
1000 |   0.0 |     1 |      0 |         0 |     1 |  +0.00 |  +0.00 | press 'o' -> ARM_OK (ramp 0%)
1800 |   0.2 |     1 |      0 |         0 |     1 |  +1.20 |  +1.20 | armed, ramp complete
1810 |  26.0 |     0 |      1 |         1 |     0 |  +0.00 |  +0.00 | tilt >= 25 deg (latch=FIRED)
1820 |   0.5 |     0 |      0 |         1 |     0 |  +0.00 |  +0.00 | upright, NO new 'o' command
```

---

### 1.3 Host Tests & Strict Header Checks

| Check | Result |
|-------|--------|
| `firmware_tests` (`test_balance_logic.c`) | **42/42 passed** (0.00 s) |
| `safety_containment_tests` (`test_safety_containment.c`) | **10/10 passed** (0.00 s) |
| `tilt_upright_repro_test` (`test_tilt_upright_repro.c`) | **1/1 passed** (exit 0) |
| `g++ -std=gnu++17 -Wall -Wextra -Werror -x c++ -fsyntax-only balance_state_logic.h` | **0 errors, 0 warnings** |
| `gcc -std=c11 -Wall -Wextra -Werror -x c -fsyntax-only balance_state_logic.h` | **0 errors, 0 warnings** |
| `python3 -m py_compile tuning_code/teensy_comms.py tuning_code/robot_tuning_gui.py` | **OK** |
| `env -u PYTHONPATH pytest tests/test_teensy_comms.py -v` | **20/20 passed** (0.04 s) |

---

### 1.4 Teensy 4.1 Verify-Compile Result (Operator-Run, Arduino IDE 2.3.6, 2026-12-26)

- **FQBN / Board:** `teensy:avr:teensy41` (`teensy4` core, `600 MHz`, `USB_SERIAL`, `-O2`, `-std=gnu++17`)
- **Platform / Toolchain:** `Teensyduino 1.62.0` (`-DTEENSYDUINO=160`), `arm-none-eabi-g++ 15.2.1`
- **Errors:** **0**
- **Warnings in sketch / header:** **0** *(only 2 upstream `-Wsign-compare` warnings in `Adafruit_BNO08x.cpp:422,522`)*
- **Resolved Libraries:**
  - `Wire @ 1.0` (`/home/aaron/.arduino15/packages/teensy/hardware/avr/1.62.0/libraries/Wire`)
  - `Adafruit BNO08x @ 1.2.7` (`/home/aaron/Arduino/libraries/Adafruit_BNO08x`)
  - `Adafruit BusIO @ 1.17.4` (`/home/aaron/Arduino/libraries/Adafruit_BusIO`)
  - `SPI @ 1.0` (`/home/aaron/.arduino15/packages/teensy/hardware/avr/1.62.0/libraries/SPI`)
  - `Adafruit Unified Sensor @ 1.2.0` (`/home/aaron/Arduino/libraries/Adafruit_Unified_Sensor`)
  - `VescUart @ 1.0.1` (`/home/aaron/Arduino/libraries/VescUart`)
  - `PID @ 1.2.0` (`/home/aaron/Arduino/libraries/PID`)
  - `EEPROM @ 2.0` (`/home/aaron/.arduino15/packages/teensy/hardware/avr/1.62.0/libraries/EEPROM`)
- **Memory Usage (Teensy 4.1):**
  - `FLASH`: `code: 89844`, `data: 23736`, `headers: 8272`, `free for files: 8004612`
  - `RAM1`: `variables: 77216`, `code: 86888`, `padding: 11416`, `free for local variables: 348768`
  - `RAM2`: `variables: 12416`, `free for malloc/new: 511872`
- **Actionable Host Warning:** `/etc/udev/rules.d/00-teensy.rules` is missing. Install before flashing over USB:
  ```bash
  cd /tmp && wget https://www.pjrc.com/teensy/00-teensy.rules
  sudo cp /tmp/00-teensy.rules /etc/udev/rules.d/
  ```

---

### 1.5 Evidence Boundary Summary

| Category | What Is Proven | What Is NOT Proven |
|----------|----------------|--------------------|
| **Simulated / Host-Tested** | Tilt-to-upright latch stays off; stop-before-diagnostics ordering + 3× zero retries; independent gyro staleness; sample validation & replay rejection; bounded recovery; strict `#` framing; arm guard; independent L/R link-loss inhibit; Jetson `#VEL` 250 ms timeout; 50 ms loop-stall latch; GUI/comms parsing & explicit buttons; Teensy 4.1 clean compile. | Actual UART/VESC reception, bus contention, stack/timing on live hardware, or `WireIMXRT` / `shtp.c` / `sh2.c` runtime behavior under real I2C faults. |
| **Logged (2026-12-26)** | On-robot IMU timeouts with USB alive (`100355`, `104544`, `154745`, `162009`, `162749`, `172445`); off-mount clean runs (`164653`, `165409`, `173055` — operator confirmed `173055` IMU held in hand, 10S ON, wheels moved, `0` timeouts, `69` `SAFETY` lines); USB `Errno 5`/`71` drops (`172215`, `173030`). | Whether the initiating fault is harness/connector, power/ground disturbance, transport/report failure, or drive EMI. |
| **Not Yet Physically Measured** | — | Actual `SCL` clock frequency (`100 kHz` expected) & rise times; `3Vo` LDO voltage under load; `VUSB` & `3.3 V` during drops; UART back-feed injection current in both directions; real VESC phase current & watchdog timeout readback; torque decay time; prospective short-circuit current. |

---

## 2. Stage 3 — Battery-Disconnected Low-Voltage Bench Runbook

### 2.1 Pre-Flight Guardrails (Before Touching Hardware)
- [ ] **10S traction battery physically disconnected** (both connectors unplugged/isolated).
- [ ] **Both motor UART cables disconnected** from Teensy `Serial1` (`0/1`) and `Serial2` (`7/8`) / FSESC.
- [ ] If uploading over USB fails due to permissions, install PJRC udev rule `00-teensy.rules` above.

### 2.2 Unpowered Physical Inspection (USB Also Unplugged)
1. Photograph current harness routing, IMU mount, Treedix `P16–P20` screw clamps, and USB connector strain relief **before moving anything**.
2. Inspect Treedix `P17` (`RST`), `P18` (`SDA`), `P19` (`SCL`), `P20` (`INT` — moved from broken `P16` screw latch), `3.3 V`, and `GND` for loose clamping, frayed strands, or pinched insulation.
3. Continuity flex-test each wire end-to-end with a multimeter while gently flexing harness segments and connector entries.
4. Repair any visible defect and log exactly what changed before proceeding.

### 2.3 Flash & USB-Only Containment Smoke Test (10S OFF, Both UARTs Disconnected)
1. Flash `work/safety-containment-20261226` (`teensy_balance_cascaded/teensy_balance_cascaded.ino`) to Teensy 4.1 via Arduino IDE 2.3.6.
2. Open Serial Monitor or updated `tuning_code/robot_tuning_gui.py` and verify:
   - [ ] Boots with `Motor Output: DISABLED`.
   - [ ] Pressing single `'o'` while disarmed prints `ARM REJECTED — single-key 'o' disabled for arming`.
   - [ ] Sending `#ARM` while tilted `> 1°` (or inside 500 ms startup guard) is rejected.
   - [ ] Holding IMU upright & settled and clicking `ARM (#ARM)` enables output with 750 ms ramp.
   - [ ] Tilting IMU past `25°` prints `TIP-OVER LATCH`; returning upright stays `DISABLED` with **no** auto-resume.
   - [ ] Clicking `CLEAR` while upright clears latch and keeps motors `DISABLED`.
   - [ ] Clicking `ARM (#ARM)` then `KILL` prints `REMOTE KILL (#KILL)` and latches `DISABLED`.
   - [ ] Clicking `ARM (#ARM)` then pressing `'o'` disarms immediately.

### 2.4 Isolated Logic Baseline & One-Variable Trials
- **Baseline:** 15 minutes stationary, USB-only, both UARTs disconnected. **Stop immediately and save log + `IMU_DIAG:` line on the first anomaly.**
- **One-variable-at-a-time trials (`3 × 5 min` per condition):**
  1. Chassis tilt (within and beyond `25°`)
  2. Harness flex (one section at a time)
  3. Individual connector wiggle (`P17–P20`, `3.3 V`/GND, IMU STEMMA QT plug, micro-USB plug)
  4. IMU movement (off-mount vs on-mount, unpowered)
  - *Never lift a live ground or power pin for fault injection.*

#### Test Record Table (Copy per Trial — Matches Workbook Page 5)

| Run ID / Log | Condition (1 variable) | Duration | Fault? (Y/N + time) | `IMU_DIAG:` Snapshot | Operator Notes / Changes |
|--------------|------------------------|----------|---------------------|----------------------|--------------------------|
| `baseline-15m` | Stationary, USB-only, UARTs off | 15 min | | | |
| `tilt-1..3` | Chassis tilt | 3 × 5 min | | | |
| `flex-1..3` | Harness flex | 3 × 5 min | | | |
| `conn-1..3` | Connector wiggle | 3 × 5 min | | | |
| `imu-1..3` | IMU mount / move | 3 × 5 min | | | |

### 2.5 Measure `SCL` Clock Baseline
- With logic power on (and an isolated / non-ground-loop-creating measurement setup), measure actual `SCL` frequency (expected **`100 kHz`** because `Adafruit_BusIO::begin()` calls `Wire.begin()` after `Wire.setClock(400000)`) and rise time before ever testing `400 kHz` post-init as a separate change.

---

## 3. Stage 4 — Powered-Test Safety Review Gate (Required Before Any 10S Connection)

Do **not** reconnect 10S or spin wheels until a qualified reviewer signs off on:
1. **Battery path & protection:** exact FSESC model, firmware versions, COMM pinouts, branch fuses, prospective short-circuit fault current, conductor sizing, DC load-break switch rating (`Nilight 90015A` transient suitability), and coordinated DC main fuse (matching exact Littelfuse BF1 142 revision or Class T).
2. **Power domains & battery safety:** both UART power orders measured for **injection current** (not just rail voltage); per-cell LiPo monitoring; reviewed regenerative-energy path (`FSESC` max 60 V incl. spikes).
3. **Independent shutdown & timing:** hardware E-stop, physical wheel-clear restraint, actual VESC watchdog timeout/brake readback, and end-to-end torque-decay timing budget (noting `95 ms` stale window + `100 ms` watchdog = `195 ms` > provisional `150 ms` target).

---

## 4. Paste-Ready Independent Review Prompt (Cursor / Claude / ChatGPT)

```text
Please perform an independent safety & correctness code review of branch
`work/safety-containment-20261226` in RoboAaron/Jetson-Demo-Bot-Johnny-5
against `origin/main` (`845e086`).

Key files changed:
- teensy_balance_cascaded/balance_state_logic.h
- teensy_balance_cascaded/teensy_balance_cascaded.ino
- tests/firmware/test_safety_containment.c
- tests/firmware/test_tilt_upright_repro.c
- tuning_code/teensy_comms.py
- tuning_code/robot_tuning_gui.py
- tests/test_teensy_comms.py
- docs/hardware/stage2_closeout_and_stage3_bench_plan.md

What has already been verified locally:
- CTest: firmware_tests (42/42), safety_containment_tests (10/10), tilt_upright_repro_test (1/1)
- g++ -std=gnu++17 -Wall -Wextra -Werror and gcc -std=c11 -Wall -Wextra -Werror on balance_state_logic.h: 0 warnings
- pytest tests/test_teensy_comms.py: 20/20 passed
- Arduino IDE 2.3.6 Teensy 4.1 verify-compile (Teensyduino 1.62.0, arm-none-eabi-g++ 15.2.1): 0 errors, 0 warnings in sketch/header

Please check specifically for:
1. Any remaining path where motor output can resume after tilt, IMU timeout, gyro staleness, IMU reset, invalid/replayed sample, loop stall, remote kill, or single-side VESC link loss without explicit `#CLEAR` + `#ARM`.
2. Any race condition between `runAngleControlISR()` and `forceImmediateMotorStop()` / `evaluate_motor_output_authorization()`, especially `motorCommandPending` and `sendMotorCurrents(..., forceZero)`.
3. Any subtle bug in `ImuFreshnessState`, `ImuRecoveryState`, `line_parser_feed_char()`, `parse_strict_float()`, `MotorLinkState`, or `HostSessionGuard` (including `millis()` wraparound, `uint64_t` timestamp wrap/zero, or unintended recovery loops).
4. Any gap between `teensy_balance_cascaded.ino`'s `IMU_DIAG:` / latch prints and `tuning_code/teensy_comms.py` / `robot_tuning_gui.py`.
5. Confirm whether anything in this diff accidentally changes `IMU_DATA_TIMEOUT_MS` (100 ms), tuned gains, `SETTINGS_MAGIC`, or the 100 kHz BusIO I2C clock baseline.
6. Note that `WireIMXRT` / `shtp.c` / `sh2.c` library internals remain unmodified on disk; call out the highest-priority remaining runtime risks to watch during Stage 3 USB-only bench testing.

Give concrete line numbers, severity, and minimal patches for anything you find.
```
