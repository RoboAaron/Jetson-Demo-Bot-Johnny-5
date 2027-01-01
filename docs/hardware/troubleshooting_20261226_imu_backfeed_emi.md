# 2026-12-26 Troubleshooting Analysis — IMU Dropouts, USB Resets & UART Back-Feed

**Date:** 2026-12-26  
**Related:** [power_and_logic_architecture.md](./power_and_logic_architecture.md) (power/logic diagrams & pinouts), [imu_drive_interference.md](./imu_drive_interference.md) (local copy of fetched 2026-12-26 interference notes), [recovery_wiring_guide.md](./recovery_wiring_guide.md) (April 2026 Teensy failure), [SPI_WIRING_GUIDE.md](../../SPI_WIRING_GUIDE.md), [imu_timeout_diag.patch](./imu_timeout_diag.patch) (**DO NOT APPLY** — superseded by Stage 2 stop-before-diagnostics containment work).  
**Firmware state during tests:** `teensy_balance_cascaded/teensy_balance_cascaded.ino` @ `f643b44` with uncommitted laptop edit `BNO085_INT_PIN = 20`. **GitHub `main` still has `BNO085_INT_PIN = 16`** until that firmware change is committed separately.

---

## 0. Hardware Changes & Facts Not Yet Reflected on Local `main` (2026-12-26)

From local copy [imu_drive_interference.md](./imu_drive_interference.md) (fetched from `origin/cursor/imu-interference-docs-5859`) and operator notes:

| Item | Current Fact | Impact |
|------|--------------|--------|
| **Current IMU** | **Adafruit BNO085 STEMMA QT breakout at `0x4A`** (onboard `AP2112K-3.3` LDO, BSS138 level shifters, SPI pins exposed). *Historical:* replaced the earlier Teyleten `GY-BNO085` clone (`0x4B`, SPI abandoned because `ADO` was not routed to MISO) on 2026-12-26. | Explains `0x4B` → `0x4A` shift. **Two different BNO085 boards** failed on the same robot/breakout/location. Switching the BNO085 to SPI is now physically possible. |
| **IMU harness partially remade** | **Parts of the IMU harness were remade** when switching to the Adafruit BNO085 breakout (mounting holes also differ). | Shared sections (remaining old wire, Treedix screw clamps, common GND, routing) remain suspects. |
| **INT pin (laptop vs GitHub `main`)** | **Laptop firmware uses Teensy Pin 20** for `BNO085_INT_PIN` because the **Treedix screw-terminal latch for Pin 16 broke** (Pin 16 itself is intact). **GitHub `main` still has Pin 16** until committed separately. | Lower risk of hidden PCB trace damage than a snapped pin; still inspect adjacent screw clamps (`Pin 17 RST`, `Pins 18/19 SDA/SCL`) for loose clamping or pinched insulation. |
| **INT pull-up (measured)** | *Historical:* earlier GY-BNO085 clone measured `128 kΩ` `INT`-to-`VCC`. After adding an external `10 kΩ` pull-up, operator measured **`9.88–9.95 kΩ`** from `INT` to `3.3 V`. | Rules out a missing pull-up as the sole cause (resets continued). |
| **Prototype deck material** | Current prototype uses **wood decks** (planned rebuild: 3 mm aluminum bottom plate; top plate TBD 6 mm Lexan vs 3 mm aluminum). | Deck material alone was not the variable in Test 3; aluminum does not attenuate low-frequency magnetic fields from motors/current. |
| **19 V Buck Converter (confirmed)** | Actual unit is a **30–60 V → 19 V, 10 A (190 W), non-isolated** waterproof buck converter (Walmart #16994717695), superseding the older `IPS-DTD24S198` (9–40 V) entry in the Sept 2025 PDF. | Top end covers 42.0 V full 10S + 45 V regen; keep 10S floor ≥ 34–35 V for sag margin above 30 V min input. |
| **FSESC / Motor ratings ambiguity** | Wiring/handoff docs say Dual Mini FSESC6.7 (70 A cont / 200 A peak per ch, 14–60 V); some setup docs say single FSESC6.7 Pro (60 A cont / 150 A peak). Exact hub motor wattage is unrecorded (typical 200–350 W @ 36 V). Wheelbase ~400 mm, wheels 165 mm. | Verify exact installed FSESC model and VESC `Battery Current Max` before sizing final fuses. |
| **Earlier Dec 24 resets** | Per [imu_drive_interference.md](./imu_drive_interference.md), earlier Dec 24 arms reset at only **`0.0–0.1 A`** commanded current. | Large wheel current is not required — FOC switching begins immediately upon arming. |
| **Unmerged failsafe branch** | `origin/cursor/firmware-failsafes-and-replay-tests-7691` (`54470fa`) has `#KILL`, `#VEL` keepalive parser (250 ms setpoint zeroing), and 21 safety unit tests (not yet merged to `main`). | Review/merge after hardware stability is resolved. |

---

## 1. Executive Summary & Observed Evidence (2026-12-26 Logs)

Two separate observations were recorded on 2026-12-26:
1. **UART back-feed hazard (confirmed when Teensy is unpowered):** Unplugging Teensy USB while the 10S pack stayed ON reproduced a **dim, pale green** power LED on the Adafruit BNO085 breakout. Because VESC 6 `PB10` (`USART3_TX`) is an active 3.3 V push-pull output, it can back-feed an unpowered Teensy through `RX1`/`RX2` ESD clamping diodes *(inferred rail voltage estimate: ~2.3–2.6 V — not measured with a multimeter yet)*. **UART back-feed is a real hazard if the 10S pack is ON while the Teensy is unpowered. It is NOT the proven cause of the on-robot IMU dropouts while USB stayed connected.**
2. **2026-12-26 isolation summary:**
   - **FSESC unpowered and armed stayed up** (`robot_log_20261226_102639.txt`, ~51 s, 0 dropouts).
   - **10S on and disarmed stayed up** (`robot_log_20261226_163531_test1_10S_disarmed.txt`, ~42 s, 0 dropouts).
   - **IMU about 1 foot off the robot stayed up while the wheels turned** (`robot_log_20261226_164653_test3_imu_off_robot.txt`). Note on log proof: **log `164653` shows `Left`/`Right` current up to `0.5 A` while `MaxI=0.5`, and the `Motor Output: ENABLED` lines in that file occur only after `MaxI` was set to `0.0`. The operator reported the wheels turning. The log alone does not prove the arm** (dry-run firmware still logs commanded current).

| Log / Test | Condition | Duration / Commanded Current | Observed Result |
|------------|-----------|------------------------------|-----------------|
| `robot_log_20261226_100355.txt` | On-robot, `INT=16`, armed (`PID`), *historical GY clone* | `MaxI=0.5A`, commanded `0.03–0.50A` | **4×** `IMU COMMUNICATION LOST` + `BNO085 SPONTANEOUS RESET` within 0.3–9 s of each arming (auto-recovered) |
| `robot_log_20261226_101830.txt` | On-robot, `INT=16`, disarmed, *historical GY clone* | ~45 s, `0.0A` | **0 drops, 0 resets** |
| `robot_log_20261226_102639.txt` | On-robot, `INT=16`, **FSESC battery OFF**, armed, *historical GY clone* | ~51 s, `MaxI=0.5A` | **0 drops, 0 resets** (proves firmware, I2C, and UART run cleanly when power stage is off) |
| `robot_log_20261226_104544.txt` | On-robot, `INT=16`, armed (`DIAG`), *historical GY clone* | `MaxI=0.5A` | **8× lost / 6× spontaneous reset** after arming; final event hung |
| `robot_log_20261226_154745.txt` | On-robot, **Adafruit BNO085 (`0x4A`, `INT=20`)** | `MaxI=0.5–0.6A` | **Disarmed dropout #1:** at `15:47:51.325` (line 162), `IMU COMMUNICATION LOST` + `BNO085 SPONTANEOUS RESET` (`15:47:51.392`, line 168) with `TUNE: mot=OFF` in `>25°` safety cutoff (`Roll` `92.38°→72.64°→48.33°`, `Left/Right=0.00`; first `'o'` arm not until `15:49:31`). Later locked up permanently (`MaxLoopUs` `66 µs`) ~19 s after arming. |
| `robot_log_20261226_162009.txt` | On-robot, Adafruit BNO085 (`0x4A`, `INT=20`), armed | `MaxI=0.5A` | Clean while disarmed; permanent silent lockup ~6 s after arming |
| `robot_log_20261226_162749.txt` | On-robot, Adafruit BNO085 (`0x4A`, `INT=20`), armed | `MaxI=0.5A` | Permanent silent lockup ~22 s after arming |
| `robot_log_20261226_163531_test1_10S_disarmed.txt` | On-robot, 10S ON, disarmed (operator-reported; file starts mid-session) | ~42 s | **0 drops, 0 resets** |
| `robot_log_20261226_163748_test2_10S_maxI0.txt` | On-robot, 10S ON, `MaxI=0.0A` (arm operator-reported; no `char: 'o'` or `ENABLED` line in file) | ~85 s, `0.0A` | **0 drops, 0 resets** |
| `robot_log_20261226_164653_test3_imu_off_robot.txt` | **IMU ~1 ft off robot**, longer power/data wires | ~103 s; `Left/Right` up to `0.5A` while `MaxI=0.5`; `ENABLED` lines occur only after `MaxI=0.0` | **0 drops, 0 resets.** Operator reported wheels turning; log alone does not prove the arm. |
| `robot_log_20261226_165409.txt` | **IMU off robot**, same boot as `test3` (`Ms:449790`) | `MaxI` swept to `4.0A`, `±2.63A` commanded | **0 drops, 0 resets**, `MaxLoopUs ≤ 4.8 ms` *(operator-reported spin; log alone does not prove VESC phase current)* |
| `robot_log_20261226_172038.txt` | Boot check | — | `I2C address not found` at both `0x4B` and `0x4A` |
| `robot_log_20261226_172115.txt` → `gui_debug_..._172215.log` | On-robot, armed | `MaxI=2.5A`, large oscillation | **Teensy dropped off USB**, followed by `OSError: [Errno 71] Protocol error` & `Errno 5: Input/output error` (same USB errors seen at `16:03–16:04`) |
| `robot_log_20261226_172445.txt` | On-robot, **fresh boot, disarmed** (zero `'o'` arm commands in file) | ~10 s (`SAFETY: Roll=-25.18°` at `17:24:48`) | **Disarmed dropout #2:** permanent `IMU COMMUNICATION LOST` at `17:24:53.148` (line 186, `TUNE: mot=OFF`) after two `LoopUs` spikes (`1303`, `1297 µs`) while Teensy stayed alive on USB. *(Note: `Left/Right:0.50` in that file is dry-run commanded current.)* |
| `robot_log_20261226_173055.txt` → `gui_debug_..._173030.log` | **Gate 0 operator-confirmed (off-mount):** IMU held in hand, 10S connected & ON, wheels observed moving, root `teensy_balance_cascaded.ino` (change since `17:24`: probably the mount) | ~167 s post-arm (`17:31:20–17:34:07`), `MaxI` raised `1.0 → 1.5 → 2.0 A` | **0 IMU timeouts, 69 `SAFETY` lines** (tilt-to-upright returns without fresh rearm). Not an on-robot pass — joins `164653`/`165409` as off-mount runs. `/dev/ttyACM0` hit `Errno 5` at `17:34:07`; reconnected on `/dev/ttyACM1` `17:34:22–17:34:36`, then `Errno 5`. |
| **Manual unplug test** | Unplugged Teensy USB with 10S ON | — | **Reproduced dim, pale green Adafruit BNO085 power LED** |

---

## 2. Red-Team Analysis & Hypotheses (Guesses Clearly Marked)

Before ordering isolators, treat these as **unproven hypotheses** to test:

1. **Back-feed does NOT explain IMU-only dropouts while USB stayed connected *(logical constraint)*.**
   - In `100355`, `104544`, `154745`, `162009`, `162749`, and `172445`, the Teensy stayed alive on USB streaming telemetry at 20 Hz while only the BNO085 dropped out.
   - Fixing UART back-feed alone will **not** fix on-robot IMU dropouts caused by wiring, power/ground noise, or I2C glitches.

2. **Test 3 confounded IMU location with mechanical vibration, mounting contact & harness flex *(experimental limitation)*.**
   - Moving the IMU ~1 ft off the robot simultaneously reduced motor magnetic field, phase-wire/FSESC switching field, mount vibration, and harness routing near the drive bay.
   - Two logged disarmed dropouts (`robot_log_20261226_154745.txt` line 162 during tilting, and `robot_log_20261226_172445.txt` line 186 with zero `'o'` arm commands) happened with `TUNE: mot=OFF`, which supports testing mechanical/harness intermittency first.

3. **Open `H_INTN` wire or clamp looks identical to a silent lockup *(firmware behavior; hardware fault is a hypothesis)*.**
   - Firmware only calls `getSensorEvent()` when `H_INTN` reads `LOW`. If the `INT` wire or clamp opens (Pin 16's screw latch broke; Pin 16 itself is intact; INT is now on Pin 20), the `10 kΩ` pull-up holds `INT` `HIGH` forever → zero reads, `MaxLoopUs` drops to `66 µs`, permanent timeout.

4. **One missed reset notice can wedge reports forever *(firmware behavior)*.**
   - If a spontaneous BNO085 reset notice is missed, reports are never re-enabled, and `main` intentionally does not pulse `RST` on timeout.
   - **Verified library bug (`Adafruit_BNO08x/src/sh2.c:747`):** `getProdIdOp` leaves `timeout_us == 0`, so calling `sh2_getProdIds()` in `loop()` on a wedged BNO085 hangs forever. Only read cached `bno08x.prodIds` from boot.

5. **Non-isolated 19 V buck defeats full galvanic isolation on the untethered robot *(circuit fact)*.**
   - The confirmed **30–60 V → 19 V, 10 A (190 W)** buck is **non-isolated**, so when running untethered off the Jetson, Jetson/Teensy `GND` ties back to 10S Battery `(-)`. `ADuM1201` UART isolators would still block UART back-feed and break the *local* FSESC↔Teensy signal ground loop, but would not float the compute domain.

6. **Adafruit BNO085 onboard LDO dropout margin *(unmeasured hypothesis)*.**
   - The Adafruit BNO085 breakout uses an onboard `AP2112K-3.3` LDO. Feeding Teensy `3.3V` into `VIN` loses LDO dropout voltage under load; **`3Vo` has not yet been measured on the bench**, so brownout margin is unknown.

7. **Cross-review safety & hardware catches (2026-12-26):**
   - **Hold off ordering isolators** until the zero-cost diagnostics split harness/breakout intermittency vs EMI vs USB drop.
   - **1000 ms VESC timeout hazard:** `docs/setup/setup_fsesc_config.md` sets a `1000 ms` timeout; if Teensy crashes mid-balance, FSESC can keep driving for 1 s. Consider `~100 ms` with `0 A` timeout brake current (test wheels raised).
   - **Remove the 16 AWG Teensy↔FSESC ground wire** if installing `ADuM1201` isolators, and use **default-HIGH** parts (`ADuM1201`, `ISO7742`) rather than default-LOW (`ADuM3211`, `ISO7742F`).
   - **Main fuse AIC & coordination:** Short-circuit current estimate of ~1,200–2,100 A *(guess assuming 20–35 mΩ loop — not measured)* exceeds Littelfuse MIDI's 58 V / 1000 A AIC rating (and a newer datasheet lists 40–150 A parts at 32 VDC). A **Class T** main fuse (`20 kA` DC AIC) coordinated above the branch fuse is safer.
   - **Finished-robot Teensy power:** Consider a dedicated `≥ 60 V`-rated `10S→5 V` buck (with `VUSB–VIN` cut) instead of powering the balance MCU solely off Jetson USB.
   - **Other missing safeguards:** Per-cell LiPo low-voltage alarms (controlled stop, not abrupt cutoff), hardware E-stop, regen-into-full-pack protection (`FSESC` max 60 V incl. spikes), and reviewing/merging `origin/cursor/firmware-failsafes-and-replay-tests-7691` (`54470fa`).

8. **Timeout diagnostic patch (**DO NOT APPLY**):**
   - [imu_timeout_diag.patch](./imu_timeout_diag.patch) is kept for reference only and is **DO NOT APPLY (superseded by Stage 2 stop-before-diagnostics containment work)**. It contains unsafe probe-before-stop ordering (inserts active I2C probe/read before motor stop dispatch), uses stack-local event storage while `getSensorEvent()` retains its pointer, consumes `wasReset()` in a second site, and assumes 400 kHz I2C before verifying the BusIO 100 kHz reset.

---

## 3. Alternative Solutions to Evaluate

| Option | Pros | Cons / Tradeoffs | Effort |
|--------|------|------------------|--------|
| **Mechanical / harness cleanup first** | Directly tests the two logged disarmed dropouts (`154745`, `172445`); zero cost to inspect clamps & wiggle-test. | Does not by itself fix USB-unplug back-feed. | Low |
| **UART back-feed blocking (`ADuM1201` ×2 default-HIGH, or diodes / series R)** | Stops back-feed when Teensy is unpowered; `ADuM1201` also breaks local FSESC↔Teensy ground loop. | Must remove 16 AWG GND wire for `ADuM1201`; verify FSESC `3.3V` pin exists first. Does not fix I2C EMI. | Low |
| **USB isolator (`DSD TECH SH-G01L`, 400 mA)** | Breaks PC AC-earth ↔ 10S ground loop on bench; protects laptop USB port. | Does not stop back-feed when USB is unplugged; probably redundant if UARTs are isolated. | Low |
| **Alt A: Switch Adafruit BNO085 from I2C → SPI** *(pins exposed on Adafruit board)* | Push-pull signaling, no I2C clock stretching. | Still needs UART back-feed protection; won't fix supply, ground, or `RST` faults. | Low–Med |
| **Alt B: Isolated CAN Bus (`ISO1042` + `FlexCAN_T4`)** | Differential twisted pair for both VESCs (CAN IDs 1 & 2 @ 500 kbps); zero back-feed by design. | Does not fix IMU dropouts; moderate firmware rewrite (`VescUart` → CAN). | Medium |
| **Alt C: SPI-native IMU (`ICM-42688-P` or `BMI088`) + Mahony/complementary filter** | Eliminates BNO085 black-box SH-2 processor; deterministic 1 kHz SPI; explicit accel weighting. | Requires filter code, gyro-bias calibration, and re-validating signs/setpoints. | Medium |
| **Alt D: EMI-at-source (twist 3-phase wires, ferrites)** | Reduces noise for all sensors; diagnostic check. | Complements rather than replaces back-feed/harness fixes. | Low |
| **Alt E: Isolated 19 V DC-DC for Jetson** | True galvanic isolation between 10S traction and compute domains when untethered. | Higher cost/size/weight; only justified if ground-coupled noise persists. | Med–High |

---

## 4. Zero-Cost Tests Before Ordering Parts

Run in order (use multi-minute runs — slowest observed failure was ~22 s — and verify real phase current in VESC Tool):

1. **Mechanical / harness test (10S unplugged, USB only):**
   - IMU mounted. Tilt, tap, and gently flex the harness and Treedix screw clamps (`P17–20`).
   - Any dropout proves a mechanical/connection fault (no motor EMI required).

2. **EMI vs vibration split:**
   - Place the IMU on a separate stand ~1 cm from its mount (not touching the chassis), same cable route, wheels raised. Run 0.5 A then 2.5 A (verify actual phase current in VESC Tool).
   - Fails off-mount → electrical coupling. Passes off-mount, fails bolted → vibration or harness.

3. **Three multimeter checks + USB / back-feed check:**
   - Measure `3Vo` on the **Adafruit BNO085** breakout (`AP2112K-3.3` LDO) during idle and load (check dropout when fed from Teensy `3.3V`).
   - Check continuity between **10S Battery `(-)`**, chassis/mounts, and FSESC heatsink (note current prototype uses **wood decks**).
   - Test laptop **on battery** (AC charger unplugged) and log `VUSB` / `3.3V` during oscillation to separate loose micro-USB vs ground-loop errors.
   - *(Already resolved: 19 V buck is confirmed **30–60 V → 19 V, 10 A, non-isolated**, Walmart #16994717695; verify only whether it is physically wired to the bus bars during bench tests.)*
