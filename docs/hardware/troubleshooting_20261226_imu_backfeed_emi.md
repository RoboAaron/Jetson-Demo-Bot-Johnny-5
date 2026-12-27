# 2026-12-26 Troubleshooting Analysis — IMU Dropouts, USB Resets & UART Back-Feed

**Date:** 2026-12-26  
**Related:** [power_and_logic_architecture.md](./power_and_logic_architecture.md) (full diagrams, pinouts & verified shopping list), [recovery_wiring_guide.md](./recovery_wiring_guide.md) (April 2026 Teensy failure), [SPI_WIRING_GUIDE.md](../../SPI_WIRING_GUIDE.md).  
**Firmware state during tests:** `teensy_balance_cascaded/teensy_balance_cascaded.ino` @ `f643b44` with uncommitted local edit `BNO085_INT_PIN` `16` → `20`.

---

## 1. Executive Summary & Observed Evidence (2026-12-26 Logs)

Two distinct failure signatures occurred on 2026-12-26:
1. **Confirmed FSESC → Teensy UART back-feed:** When Teensy loses USB 5 V while the 10S battery is ON, the Flipsky Dual Mini FSESC6.7 Pro holds its UART `TX` pins idle-HIGH at 3.3 V and back-feeds current through Teensy `RX1`/`RX2` ESD clamping diodes onto the unpowered Teensy `3.3V` rail (~2.5 V), leaving the GY-BNO085 LED **dim, pale green** and locking up both ICs. Reproducing the USB unplug with 10S ON reproduced this exact LED state.
2. **IMU dropouts / lockups while Teensy stayed alive on USB:** Throughout the day, the BNO085 repeatedly dropped out (`IMU COMMUNICATION LOST` → either `SPONTANEOUS RESET` in the morning or permanent silent `H_INTN` wedge in the afternoon) under motor load — *and twice while disarmed (`mot=OFF`)*.

| Log / Test | Condition | Duration / Current | Observed Result |
|------------|-----------|--------------------|-----------------|
| `robot_log_20261226_100355.txt` | On-robot, `INT=16`, armed (`PID`) | `MaxI=0.5A`, actual `0.03–0.50A` | **4×** `IMU COMMUNICATION LOST` + `BNO085 SPONTANEOUS RESET` within 0.3–9 s of each arming (auto-recovered in ~30–77 ms) |
| `robot_log_20261226_101830.txt` | On-robot, `INT=16`, disarmed | 45 s, `0.0A` | **0 drops, 0 resets** |
| `robot_log_20261226_102639.txt` | On-robot, `INT=16`, armed | 51 s, `MaxI=0.5A` | **0 drops, 0 resets** *(anomaly — verify whether 10S battery was OFF during this run)* |
| `robot_log_20261226_104544.txt` | On-robot, `INT=16`, armed (`DIAG`) | `MaxI=0.5A` | **8× lost / 6× spontaneous reset** after arming; final event hung permanently |
| `robot_log_20261226_154745.txt` | On-robot, post-rewire (`INT=20`, `0x4A`) | `MaxI=0.5–0.6A` | **Disarmed reset at `15:47:51` (`mot=OFF`) while tilting `R: 92°→48°`**, then permanent silent lockup (`MaxLoopUs` dropped to `66 µs`) ~19 s after arming |
| `robot_log_20261226_162009.txt` | On-robot, `INT=20`, `0x4A`, armed | `MaxI=0.5A` | Clean while disarmed; permanent silent lockup **~6 s** after arming |
| `robot_log_20261226_162749.txt` | On-robot, `INT=20`, `0x4A`, armed | `MaxI=0.5A` | Permanent silent lockup **~22 s** after arming |
| `robot_log_20261226_163531_test1_10S_disarmed.txt` | On-robot, 10S ON, disarmed | 41 s | **0 drops, 0 resets** — rules out static 10S / FSESC idle power |
| `robot_log_20261226_163748_test2_10S_maxI0.txt` | On-robot, 10S ON, `MaxI=0.0A` | 85 s | **0 drops, 0 resets** — rules out UART traffic / zero-current FOC idle |
| `robot_log_20261226_164653_test3_imu_off_robot.txt` | **IMU off-robot**, armed at `MaxI=0.0A` | 103 s, `0.0A` | **0 drops, 0 resets** (`MaxI` was lowered to `0.0A` before arming) |
| `robot_log_20261226_165409.txt` | **IMU off-robot**, same boot as `test3` (`Ms:449790`) | `MaxI` swept to **`4.0A`**, **`±2.63A`** commanded | **0 drops, 0 resets**, `MaxLoopUs ≤ 4.8 ms` *(note: verify motors were physically drawing ±2.63 A)* |
| `robot_log_20261226_172038.txt` | Boot check | — | `I2C address not found` at both `0x4B` and `0x4A` |
| `robot_log_20261226_172115.txt` → `gui_debug_..._172215.log` | On-robot, armed | `MaxI=2.5A`, violent oscillation (`±9 rad/s`) | **Teensy died on USB**, followed by `OSError: [Errno 71] Protocol error` & `Errno 5: Input/output error` (same USB error seen earlier at `16:03–16:04`) |
| `robot_log_20261226_172445.txt` | On-robot, **`mot=OFF` (disarmed)** | 10 s | Permanent IMU lockup at `17:24:53` after two `1.3 ms` `LoopUs` spikes while **Teensy stayed alive** |
| **Manual unplug test** | Unplugged Teensy USB with 10S ON | — | **Reproduced exact dim, pale green IMU power LED state** |

---

## 2. Red-Team Analysis: Why Our Diagnosis & Plan Could Be Wrong

Before spending money or rebuilding the harness, treat these as active counter-hypotheses:

1. **Back-feed explains USB-drop lockups — NOT why the BNO085 died while Teensy stayed alive.**
   - In `100355`, `104544`, `154745`, `162009`, `162749`, and `172445`, Teensy kept streaming telemetry at 20 Hz on USB while only the BNO085 died.
   - Fixing back-feed alone (even with `ADuM1201` or diodes) will **not** fix on-robot BNO085 crashes if the root cause is I2C EMI, mechanical harness intermittency, or IMU rail brownout.

2. **`test3` + `165409` confounded EMI proximity with mechanical vibration & wire flex.**
   - Moving the IMU off-robot removed **both** radiated/inductive EMI *and* chassis vibration/cable tension.
   - Two disarmed failures happened at `0.0 A` while moving/tilting (`154745` at `15:47:51` with `R: 92°→48°`, and `172445` at `17:24:53` with `mot=OFF`). That strongly implicates **mechanical intermittency, loose crimps/DuPont pins, or a cracked solder joint** on the IMU harness as a co-factor — or even the primary trigger.

3. **A non-isolated Jetson 19 V buck defeats full galvanic isolation on the untethered robot.**
   - Our shopping list adds `ADuM1201` isolators on the VESC UARTs. On a PC bench (laptop on battery or via USB isolator), that provides complete galvanic isolation.
   - On the untethered robot, however, if the 19 V Jetson buck is **non-isolated**, Jetson/Teensy `GND` is still tied to 10S Battery `(-)`. The `ADuM1201` isolators still **100% eliminate UART back-feed** and break the *local* FSESC↔Teensy signal ground loop, but do **not** float the compute domain away from traction ground.

4. **GY-BNO085 onboard LDO brownout margin.**
   - Many GY-BNO085 breakout boards pass `VCC` through an onboard 3.3 V LDO (e.g., `662K`, `XC6206`, `AMS1117`). Feeding Teensy `3.3V` into that `VCC` pin loses the LDO's dropout voltage (~0.1–1.0 V depending on regulator), potentially running the BNO085 near **2.9–3.1 V** — already close to brownout before any switching ripple arrives.

5. **Known BNO085 + Teensy 4.1 400 kHz I2C fragility & unexplained `0x4B`→`0x4A` shift.**
   - The BNO085 is notorious for I2C clock-stretching lockups on i.MX RT1062 (Teensy 4.1), especially in high-EMI BLDC environments.
   - The afternoon shift from address **`0x4B` → `0x4A`** coincided with the failure mode changing from *reset-and-recover* to *permanent silent `H_INTN` wedge* (and `INT` moving from Pin 16 to Pin 20, right next to Pin 19 `SCL0`). Verify whether `SA0`/`DI`, `PS0`/`PS1`, or a swapped/marginal breakout board is causing intermittent behavior.

6. **Aluminum chassis unintended ground path.**
   - Hub motor axles → aluminum motor mounts → aluminum base plate → standoffs can couple PWM switching noise directly into the chassis, or form a hidden ground loop if any FSESC heatsink, mounting screw, or Jetson standoff shorts chassis to `GND`.

7. **Firmware silent-wedge handling.**
   - `teensy_balance_cascaded.ino` intentionally avoids pulsing `BNO085_RST_PIN` or clocking out a stuck I2C bus on timeout. That is good during root-cause debugging (so hardware faults aren't masked), though once hardware is healthy, bounded fault-recovery (keeping motors disarmed!) may be worth adding to avoid manual cold power cycles.

---

## 3. Alternative Solutions to Evaluate

| Option | Pros | Cons / Tradeoffs | Effort |
|--------|------|------------------|--------|
| **Recommended baseline: `ADuM1201` (×2) on UARTs + USB isolator + short I2C + caps** | Zero firmware changes; stops UART back-feed completely; breaks PC↔10S ground loop; cheap and fast. | Keeps BNO085 on 400 kHz I2C (still sensitive to clock-stretch/EMI); non-isolated 19 V buck still ties Jetson GND to 10S `(-)` on robot. | Low |
| **Alt A: Switch BNO085 from I2C → SPI** *(see [SPI_WIRING_GUIDE.md](../../SPI_WIRING_GUIDE.md))* | Push-pull signals (far better EMI immunity than open-drain I2C), no clock stretching, 1–3 MHz deterministic reads, lower Teensy loop stalls. | Still needs UART isolation (`ADuM1201` / diodes) for VESC back-feed; more wires to route (6–7 vs 5); small firmware init switch. | Low–Med |
| **Alt B: Switch Dual UART → Isolated CAN Bus (`ISO1042` + Teensy 4.1 `FlexCAN_T4`)** | Differential twisted pair (best EMI immunity on motor robots); **one** isolated 2-wire bus controls *both* VESCs (already configured CAN IDs 1 & 2 @ 500 kbps); zero back-feed by design. | Requires replacing `VescUart` with VESC CAN frames in firmware (moderate rewrite/testing). | Medium |
| **Alt C: Replace BNO085 with SPI-native IMU (`ICM-42688-P` or `BMI088`) + Mahony / Complementary Filter on Teensy 4.1** | Eliminates the BNO085's black-box internal SH-2 MCU (no spontaneous SH-2 resets, no clock stretching); deterministic 1 kHz SPI; Teensy 4.1 600 MHz M7 FPU computes fusion in < 10 µs; full control over accel weighting during hard wheel torque saves. | Requires ~50 lines of filter code, boot gyro-bias calibration, and re-validating angle sign/setpoint. | Medium |
| **Alt D: EMI-at-the-source fixes** | Fair-Rite Mix 31/43 clamp-on ferrites around each motor's bundled 3-phase cable (common-mode choke), tight phase-wire twisting, checking FSESC FOC switching freq, verifying chassis grounding. Reduces noise for *all* sensors (LiDAR, OAK-D, IMU). | Complements (does not replace) UART back-feed isolation. | Low |
| **Alt E: Isolated 19 V DC-DC converter for Jetson** | Achieves true full galvanic isolation between the 10S traction domain and the Jetson/Teensy compute domain even when untethered. | Higher cost/size/weight and slightly lower efficiency; only needed if ground-coupled noise persists after Alt A/B/D + UART isolation. | Med–High |

---

## 4. Four Fast Zero-Cost Experiments Before Ordering Parts

Run these in order — they take ~5 minutes total and eliminate the biggest confounders:

1. **EMI vs Vibration split (60 s):**
   - Hold the IMU *mechanically decoupled* (in your hand or resting on soft foam, not touching the chassis) **right next to the FSESC and motor phase wires** while driving 2–3 A.
   - If it **dies there** → radiated/inductive EMI is proven.
   - If it **survives there** and dies when bolted to the robot → mechanical vibration / connector intermittency is the culprit.

2. **IMU harness wiggle test (30 s):**
   - With the **10S battery OFF** (USB only), gently flex and tap each wire, solder joint, and connector on the IMU harness while watching for `IMU COMMUNICATION LOST` or `I2C address not found`.

3. **Three multimeter checks (2 min):**
   - Continuity between **10S Battery `(-)`**, **aluminum chassis**, **motor mounts**, and **FSESC heatsink** (look for unintended ground loops).
   - Read the tiny regulator chip marking on the **GY-BNO085** breakout and measure the *post-regulator* `3.3V` voltage right at the BNO085 decoupling cap (check for LDO dropout).
   - Read the exact input voltage label on the physical **`IPS-DTD24S198`** buck converter (verify max input vs 42.0 V full 10S charge).

4. **Laptop-on-battery test:**
   - Unplug your laptop's AC charger while running the on-robot test to see whether the USB `Errno 71` / `Errno 5` disconnects disappear when AC earth ground is removed.
