# Power & Logic Architecture — Johnny-5 Self-Balancing Robot

**Date:** 2026-12-26  
**Purpose:** Single-page hardware reference for power distribution, logic/signal wiring, galvanic isolation, known design gaps, and bench debugging.  
**Sources:** `power_wiring_diagram_ESC60A_Jetson10A_no_main_fuse.pdf`, `robotics_inventory_costs.md`, `robotics_project_overview.md`, `docs/hardware/recovery_wiring_guide.md`, `docs/delivery/JETSON_SETUP_CURRENT_STATE.md`, `ldrobot_lidar_ros2/docs/hardware_setup.md`, `esp32/ps3_bridge/ps3_bridge.ino`, and `teensy_balance_cascaded/teensy_balance_cascaded.ino`.  
**Related:** [imu_drive_interference.md](./imu_drive_interference.md) (local copy of 2026-12-26 interference notes), [troubleshooting_20261226_imu_backfeed_emi.md](./troubleshooting_20261226_imu_backfeed_emi.md) (2026-12-26 logs, red-team analysis, alternatives, and pre-purchase checks), [imu_timeout_diag.patch](./imu_timeout_diag.patch) (unapplied timeout diagnostic logging patch).

> [!WARNING]
> **UART back-feed hazard (confirmed when unpowered):** If the 10S pack is ON while the Teensy 4.1 is unpowered (USB unplugged or dropped), the FSESC UART TX lines hold 3.3 V and back-feed the Teensy `3.3V` rail through GPIO clamping diodes (inferred/unmeasured rail voltage estimate: ~2.3–2.6 V; observed symptom: dim pale green IMU power LED and lockup). **This is a real hazard when the Teensy is unpowered, but it is NOT the proven cause of the on-robot IMU dropouts while USB stayed connected.**
>
> **19 V Buck Converter (Confirmed 2026-12-26):** The actual unit is a **30–60 V → 19 V, 10 A (190 W), non-isolated** waterproof buck converter (Walmart #16994717695), superseding the older `IPS-DTD24S198` (9–40 V) entry in the Sept 2025 PDF. Top end covers 42.0 V full 10S + 45 V regen; keep 10S discharge floor ≥ 34–35 V so load sag does not dip below its 30 V minimum input.

---

> [!NOTE]
> **Update 2026-12-31.** This page was written on 2026-12-26. Since then, two `ADuM1201` isolators were fitted (2026-12-28) and the direct Teensy-FSESC ground wire is gone.
> The controller is confirmed as a Dual Mini FSESC6.7 with a 100 ms command timeout. Where text below calls the isolators "planned" or "optional", it is out of date.
> The [wiring diagram](current_wiring_diagram.png) is current. To change it, edit and run [`wiring_diagram.py`](wiring_diagram.py).

---

## 1. System Overview & Physical Deck Layout

| Deck | Components | Role & EMI Notes |
|------|------------|------------------|
| **Lower Deck** | 2× HRB 5S 5000 mAh 100C LiPo (series = 10S, 30.0–42.0 V), XT90-S anti-spark, Nilight 90015A battery switch, RECOIL BPG4 / DS21-516 150 A bus bars, Flipsky Dual Mini FSESC6.7 Pro (note: exact installed model — Dual Mini vs single FSESC6.7 Pro — needs physical confirmation), 2× Gyroor 6.5" 36 V hub motors (16 AWG 3-phase + Hall; exact wattage unrecorded) | High-current switching domain. Keep motor phase leads tightly twisted together to minimize radiated magnetic loop area. |
| **Middle Deck (planned)** | Branch fuses (60 A ESC, 10 A compute), 30–60 V → 19 V 10 A non-isolated buck converter, NVIDIA Jetson AGX Orin Dev Kit | Grounded aluminum plate (planned rebuild) only helps high-frequency E-field noise if layout also separates power & IMU; it does not attenuate low-frequency magnetic fields. |
| **Upper Deck / Mast** | PJRC Teensy 4.1 on Treedix breakout (**laptop firmware uses `BNO085_INT_PIN = 20` because the Pin 16 screw-terminal latch broke; Pin 16 itself is intact; GitHub `main` still has Pin 16 until committed separately**), **Adafruit BNO085 STEMMA QT IMU (`0x4A`)** (historical note: replaced the earlier Teyleten GY-BNO085 clone at `0x4B` on 2026-12-26; parts of the IMU harness were remade during the swap), plus USB sensors: LDROBOT STL-19P LiDAR, Luxonis OAK-D Pro, ReSpeaker mic array, ESP32 PS3 bridge | Low-voltage logic & sensing domain. Current prototype uses **wood decks**. |

---

## 2. Full Power Distribution Diagram

### 2.1 Mermaid Block Diagram

```mermaid
flowchart LR
    BAT["2x 5S 5000mAh LiPo in Series (10S: 30.0V-42.0V, 37.0V nom)"]
    MFUSE["RECOMMENDED: Verified DC-rated Main Fuse (Class T preferred; missing in original)"]
    SHUT["XT90-S Anti-Spark + Nilight 90015A Switch"]
    BUS["RECOIL 150A Bus Bars (BPG4 / DS21-516)"]

    F60["60A Slow-Blow Fuse (12 AWG short run)"]
    ESC["Flipsky Dual Mini FSESC6.7 Pro (verify exact model)"]
    MOTL["Left 6.5in Hub Motor (36V, 16 AWG 3-ph + Hall)"]
    MOTR["Right 6.5in Hub Motor (36V, 16 AWG 3-ph + Hall)"]

    F10["10A Fuse (16-18 AWG)"]
    BUCK["19V Buck: 30-60V -> 19V 10A (190W, non-isolated, CONFIRMED)"]
    JET["NVIDIA Jetson AGX Orin Dev Kit (19V)"]

    UBEC["Optional 5V UBEC (needs 3-5A fuse & >=60V input rating)"]
    TEENSY["Teensy 4.1 (USB 5V power on bench; cut VUSB-VIN if using UBEC)"]
    IMU["Adafruit BNO085 IMU 0x4A (3.3V from Teensy + local decoupling)"]
    USBPER["USB Peripherals: OAK-D Pro, LD19 LiDAR (~200mA), ESP32, ReSpeaker"]

    ISO["Planned Isolation Option (ADuM1201 x2 or ISO7742, default-HIGH)"]

    BAT --> MFUSE --> SHUT --> BUS
    BUS --> F60 --> ESC
    ESC --> MOTL
    ESC --> MOTR
    ESC -. "FSESC COMM 3.3V & GND (verify pin exists; NEVER 5V BEC)" .-> ISO

    BUS --> F10 --> BUCK --> JET
    JET -- "USB 5V" --> TEENSY
    JET -- "USB 5V" --> USBPER
    TEENSY -- "3.3V" --> IMU
    TEENSY -. "Teensy 3.3V & GND (Side 1 only)" .-> ISO

    BUS -. "optional, verify rating & fuse" .-> UBEC
    UBEC -. "5V (do NOT parallel with USB 5V)" .-> TEENSY
```

### 2.2 ASCII Power Schematic (with Fusing & Ground Domains)

```text
  [5S LiPo A]──(series)──[5S LiPo B]
   18.5V nom              18.5V nom     (10S total: 30.0V empty / 37.0V nom / 42.0V full)
        │                      │
       (+)                    (-)
        │                      │
   [Main DC Fuse]              │        <-- RECOMMENDED (not in Sept 2025 PDF; Class T preferred)
        │                      │
   [XT90-S Anti-Spark]         │        <-- Must be last-to-connect / make-break spark guard
   [Nilight 90015A Sw]         │            (if closed after XT90-S, switch takes cap inrush!)
        │                      │
   ═════╧══════ RECOIL 150A ═══╧═════   <-- BPG4 / DS21-516 bus bars
    │           │             │
    │ 12 AWG    │ 16-18 AWG   │ (optional, 18-20 AWG)
    │ (short)   │             │
   [60A slow]  [10A fuse]    [3-5A fuse]
    │           │             │
    ▼           ▼             ▼
  ┌─────────┐ ┌───────────┐ ┌───────────────────────────┐
  │ Dual    │ │ Buck      │ │ Optional 5V UBEC          │
  │ Mini    │ │ 30-60V -> │ │ CAUTION: must be rated    │
  │ FSESC   │ │ 19V @ 10A │ │ >= 60V input!             │
  │ 6.7 Pro │ │ (190W,    │ │ If feeding Teensy VIN,    │
  │ (verify │ │ non-isol; │ │ CUT VUSB-VIN pad on       │
  │  model) │ │ keep>=34V)│ │ Teensy 4.1 underside!     │
  └─┬───┬───┘ └─────┬─────┘ └───────────────────────────┘
    │   │           │ 19V
    ▼   ▼           ▼
  [Hub] [Hub]  ┌──────────────────────────┐
   L     R     │ Jetson AGX Orin Dev Kit  │  (or Dev PC USB during bench tuning)
  16 AWG 3-ph  └─┬────┬────┬────┬────┬────┘
  (twisted)      │    │    │    │    │   USB 5V
                 ▼    ▼    ▼    ▼    ▼
              Teensy OAK-D LD19 ESP32 ReSpeaker
               4.1   Pro  LiDAR PS3
                 │
                 └──► 3.3V regulator (250mA max) ──► [100nF + 10uF rec.] ──► Adafruit BNO085 (0x4A)

  GROUND DOMAINS (if VESC UART digital isolators are installed — REMOVE direct 16 AWG GND wire!):
    • High-Current Domain: Battery(-) ── Bus Bar(-) ── FSESC GND ── Isolator Side 2 GND
    • Logic Domain:        Jetson/PC USB GND ── Teensy GND ── BNO085 GND ── Isolator Side 1 GND
    • Note: On the untethered robot, the non-isolated 19V buck ties Jetson/Teensy GND back
            to 10S Battery(-). UART isolators still block UART back-feed and break the local
            FSESC<->Teensy signal ground loop, but do not float the compute domain.
```

> [!CAUTION]
> **Power Safety Notes:**
> - **INA3221 Voltage Limit:** The `HiLetgo INA3221` sensors in inventory are rated for **26 V max** bus voltage. **Never** wire them across the 10S pack (30–42 V). Only use them on the 19 V Jetson rail, a 5 V rail, or a single 5S pack (≤ 21 V).
> - **Anti-Spark Order:** An `XT90-S` anti-spark connector only suppresses the inrush spark if it makes contact *while the Nilight switch is already ON*. If you plug in the XT90-S first and flip the Nilight switch second, the switch contacts absorb the full capacitor inrush arc.
> - **USB + UBEC Conflict:** Never feed external 5 V into Teensy `VIN` while USB is connected unless you cut the `VUSB–VIN` solder bridge on the underside of the Teensy 4.1.
> - **Remove Direct GND Wire When Installing Isolators:** If installing `ADuM1201` / `ISO7742` UART isolators, you **must remove** the 16 AWG Teensy↔FSESC ground wire from April's `recovery_wiring_guide.md`, or the isolators isolate nothing. Use **default-HIGH** parts (`ADuM1201`, `ISO7742`) — avoid default-LOW (`ADuM3211`, `ISO7742F`).
> - **VESC Timeout & Finished-Robot Teensy Power:** `docs/setup/setup_fsesc_config.md` lists a `1000 ms` timeout; consider lowering VESC UART timeout to `~100 ms` with `0 A` timeout brake current (test wheels raised) so a Teensy crash does not keep driving for a full second. On the finished robot, consider powering Teensy from a dedicated `≥ 60 V`-rated `10S→5 V` buck (with `VUSB–VIN` cut) instead of relying solely on Jetson USB.
> - **Main Fuse Rating & Interrupting Current:** Verify exact FSESC model & `Battery Current Max` setting before finalizing fuse sizes. Estimated short-circuit current for a 10S LiPo (guess assuming 20–35 mΩ total loop resistance — not measured) is ~1,200–2,100 A. Littelfuse's MIDI 58 V rating (`1000 A` AIC) is tight against that estimate, and a newer datasheet lists `40–150 A` parts at `32 VDC`. A **Class T** main fuse (`20 kA` DC AIC) coordinated above the branch fuse is safer. Verify existing `60 A` and `10 A` fuses are not 32 V automotive parts.

---

## 3. Full Logic, Signal & Pinout Architecture

### 3.1 Mermaid Signal & Protocol Diagram

```mermaid
flowchart TD
    HOST["Host Compute: Jetson AGX Orin Dev Kit (or Dev PC during tuning)"]

    subgraph USB["USB Bus (Host Powered)"]
        TEENSY["Teensy 4.1 on Treedix Breakout (USB CDC 2,000,000 baud, /dev/ttyACM0)"]
        LIDAR["LDROBOT STL-19P LiDAR (CP2102 230,400 baud, /dev/ldlidar, PWM->GND)"]
        OAKD["Luxonis OAK-D Pro (USB 3, Myriad X 03e7)"]
        ESP32["ESP32 PS3 Bridge (USB Serial 115,200 baud, JSON 20Hz)"]
        MIC["ReSpeaker Mic Array (USB Audio)"]
    end

    PS3["PS3 DualShock Controller (Bluetooth)"]

    subgraph IMUBUS["I2C Bus (400 kHz, short twisted pair with GND)"]
        IMU["Adafruit BNO085 IMU (0x4A, 200Hz RV + 100Hz Gyro)"]
    end

    subgraph ISOLATION["Optional/Planned Galvanic Isolation (115,200 baud UART)"]
        ISO1["ADuM1201 #1 or ISO7742 Ch1-2 (Left VESC UART)"]
        ISO2["ADuM1201 #2 or ISO7742 Ch3-4 (Right VESC UART)"]
    end

    subgraph FSESC["Flipsky Dual Mini FSESC6.7 Pro (10S Powered Domain)"]
        VL["Left VESC COMM (STM32F4, 3.3V logic, TX/RX/GND)"]
        VR["Right VESC COMM (STM32F4, 3.3V logic, TX/RX/GND)"]
    end

    HOST -- "USB (ADuM3160/4160 optional on PC bench)" --> TEENSY
    HOST -- "USB" --> LIDAR
    HOST -- "USB 3" --> OAKD
    HOST -- "USB" --> ESP32
    HOST -- "USB" --> MIC
    PS3 -. "BT" .-> ESP32

    TEENSY <-- "Pins 18 SDA0 / 19 SCL0" --> IMU
    TEENSY -- "Pin 17 RST (active-low)" --> IMU
    IMU -- "Pin 20 H_INTN (laptop FW; GitHub main has Pin 16)" --> TEENSY

    TEENSY <-- "Pin 0 RX1 / Pin 1 TX1" --> ISO1
    ISO1 <-- "TX / RX" --> VL

    TEENSY <-- "Pin 7 RX2 / Pin 8 TX2" --> ISO2
    ISO2 <-- "TX / RX" --> VR
```

### 3.2 Detailed ASCII Logic & Isolation Wiring Schematic

```text
                                ┌────────────────────────────────┐
                                │   Jetson AGX Orin (or Dev PC)  │
                                └──────────────┬─────────────────┘
                                               │ USB (optional ADuM3160/4160 USB isolator on PC bench)
                                               ▼
  ┌──────────────────────────┐  ┌────────────────────────────────┐
  │   Adafruit BNO085 IMU    │  │    Teensy 4.1 (Treedix Brkout) │
  │  (STEMMA QT, 0x4A)       │  │                                │
  │                          │  │  Pin 13 (LED) ── onboard HIGH  │
  │  VIN ◄── 3.3V ─┬─────────┼──┤  3.3V (250mA max)              │
  │  (100nF+10uF   │         │  │  GND  ──────────────────┐      │
  │   recommended) │         │  │  GND                    │      │
  │  GND ──────────┴─────────┼──┤  Pin 18 (SDA0)          │      │
  │  SDA ◄───────────────────┼──┤  Pin 19 (SCL0)          │      │
  │  SCL ◄───────────────────┼──┤  Pin 17 (active-low)    │      │
  │  RST ◄───────────────────┼──┤  Pin 20 (H_INTN)*       │      │
  │  INT ───┬────────────────┼──┤  Pin 15 (INPUT_PULLUP)  │      │
  │      [10kΩ ext pull-up;  │  │  Pin 16: UNUSED         │      │
  │       meas. 9.88-9.95kΩ] │  │   (screw latch broke;   │      │
  │  Addr: 0x4A (default)    │  │    pin itself intact)   │      │
  └──────────────────────────┘  │  Pin 0  (RX1) ◄──┐      │      │
                                │  Pin 1  (TX1) ──┐│      │      │
   *Laptop FW uses Pin 20;      │  Pin 7  (RX2) ◄─┼┼──┐   │      │
    GitHub main still has P16.  │  Pin 8  (TX2) ──┼┼─┐│   │      │
                                └─────────────────┼┼─┼┼───┼──────┘
                                                  ││ ││   │
                                   Teensy 3.3V ───┼┼─┼┼───┼──┐
                                                  ││ ││   │  │
                     ┌────────────────────────────┴┴─┴┴───┴──┴────────────────────────────┐
                     │          GALVANIC ISOLATION BARRIER (installed 2026-12-28)         │
                     │          (direct 16 AWG GND wire removed)                          │
                     │                                                                    │
                     │   Side 1 (Teensy Domain)      ║   Side 2 (FSESC Domain)            │
                     │   VDD1 = Teensy 3.3V          ║   VDD2 = FSESC COMM 3.3V (verify!) │
                     │   GND1 = Teensy GND           ║   GND2 = FSESC COMM GND            │
                     │                               ║                                    │
                     │   [ADuM1201 #1] (Left VESC)   ║                                    │
                     │     Pin 1 TX1 ──► VIB ────────╫───► VOB ──► Left FSESC RX          │
                     │     Pin 0 RX1 ◄── VOA ────────╫───◄ VIA ◄── Left FSESC TX          │
                     │                               ║                                    │
                     │   [ADuM1201 #2] (Right VESC)  ║                                    │
                     │     Pin 8 TX2 ──► VIB ────────╫───► VOB ──► Right FSESC RX         │
                     │     Pin 7 RX2 ◄── VOA ────────╫───◄ VIA ◄── Right FSESC TX         │
                     │                               ║                                    │
                     │   (Alternative: single 4-ch ISO7742 / ADuM1402 for both VESCs)     │
                     └───────────────────────────────╫────────────────────────────────────┘
                                                     ║
                                       [Flipsky Dual Mini FSESC6.7 Pro]
                                       • COMM 5V BEC pin: CUT / DO NOT CONNECT
                                       • Verify 3.3V / TX / RX / GND with multimeter!
```

### 3.3 Fallback Bench Circuit (Non-Isolated Back-Feed Blocking)

If testing before deciding on digital isolators, this blocks FSESC `TX` from back-feeding an unpowered Teensy (does **not** break any ground loop):

```text
                           Teensy 3.3V
                               │
                            [4.7 kΩ]
                               │
  FSESC TX ──── |<| ───────────┴──── Teensy RX (Pin 0 or Pin 7)
          (cathode to FSESC,
           anode to Teensy;
           BAT54 / 1N5819 / 1N4148)

  Teensy TX (Pin 1 or Pin 8) ──── [1 kΩ] ──── FSESC RX
```

- When **FSESC TX = 3.3 V** and Teensy is **OFF (0 V)**: diode is reverse-biased, blocking DC back-feed into Teensy.
- When **FSESC TX = 0 V** and Teensy is **ON**: diode pulls Teensy RX down to typical forward drop (~0.3 V Schottky or ~0.6 V 1N4148 — datasheet typical, not measured on this bench), below Teensy 4.1's `0.99 V` logic-low threshold.
- *(Alternative quick test: `1–4.7 kΩ` series resistors on all four UART lines limit back-feed current without diodes; verify `Teensy 3.3V` stays near 0 V with USB unplugged before relying on them.)*

### 3.4 Teensy 4.1 Pin Assignment Table

| Teensy Pin | Signal / Constant | Direction | Connects To | Notes |
|------------|-------------------|-----------|-------------|-------|
| `Pin 0` | `Serial1 RX1` | IN | Left FSESC `TX` (through ADuM1201 isolator) | 115,200 baud |
| `Pin 1` | `Serial1 TX1` | OUT | Left FSESC `RX` (through ADuM1201 isolator) | 115,200 baud |
| `Pin 7` | `Serial2 RX2` | IN | Right FSESC `TX` (through ADuM1201 isolator) | 115,200 baud |
| `Pin 8` | `Serial2 TX2` | OUT | Right FSESC `RX` (through ADuM1201 isolator) | 115,200 baud |
| `Pin 13` | `LED_BUILTIN` | OUT | Onboard LED | Driven solid `HIGH` in `setup()` |
| `Pin 15` | Unused | IN_PULLUP | — | Pulled up in `setup()` to reduce coupling near I2C |
| `Pin 16` | Former `BNO085_INT_PIN` | Unused (laptop) | — | Treedix screw-terminal latch broke (**pin itself intact**); **GitHub `main` still lists Pin 16** until laptop FW change is committed separately |
| `Pin 17` | `BNO085_RST_PIN` | OUT | Adafruit BNO085 `RST` | Active-low; held LOW until power/VESCs settle |
| `Pin 18` | `Wire SDA0` | BIDIR | Adafruit BNO085 `SDA` | 400 kHz I2C; keep short and twisted with GND |
| `Pin 19` | `Wire SCL0` | BIDIR | Adafruit BNO085 `SCL` | 400 kHz I2C; keep short and twisted with GND |
| `Pin 20` | `BNO085_INT_PIN` (laptop FW) | IN | Adafruit BNO085 `H_INTN` | Active-low, external 10 kΩ pull-up (**measured `9.88–9.95 kΩ`** to `3.3 V`); moved on laptop FW after Pin 16 screw latch broke (`main` still has Pin 16) |
| `Pin 28` | `Serial7 RX7` | IN | ESP32 `GPIO 17` | Planned: phone driving. Not wired |
| `Pin 29` | `Serial7 TX7` | OUT | ESP32 `GPIO 16` | Planned: battery status. Not wired |
| `Pin 30` | `BUZZER_PIN` | OUT | Active buzzer module | Planned: low battery. Not wired |
| `3.3V` | Regulated out | OUT | Adafruit BNO085 `VIN` (check `3Vo` under load) | 250 mA max from Teensy TLV75733P LDO; Adafruit board has onboard `AP2112K-3.3` LDO |
| `GND` | Logic ground | — | Adafruit BNO085 `GND` + isolator side 1 `GND` | Not connected to FSESC ground |
| `USB` | CDC serial + 5 V | BIDIR | Jetson AGX Orin / Dev PC | 2,000,000 baud (`/dev/ttyACM0`). Planned: the Jetson's USB-A ports beside its 40-pin header, one for the Teensy and one for the ESP32. Do not also join their 5 V pins |

*Historical IMU note:* Prior to 2026-12-26, a Teyleten Robot `GY-BNO085` clone (`0x4B`, SPI abandoned because `ADO` was not routed to MISO) was used; it was swapped for the **Adafruit BNO085 STEMMA QT** breakout (`0x4A`, SPI pins exposed) after repeated resets, and parts of the IMU harness were remade during the swap.

### 3.5 Standard Flipsky Dual Mini FSESC6.7 Pro COMM Port Reference

*(JST-PH 2.0 mm, 7- or 8-pin depending on revision. **Always verify every pin with a multimeter before connecting** — Flipsky pin order, wire colors, and whether `3.3V` is populated on the pigtail vary across batches.)*

| Pin # | Typical Function | Voltage | Connection |
|-------|------------------|---------|------------|
| 1 | `ADC2` | Analog | Unused |
| 2 | `RX` (or `RX/SCL`) | 3.3 V logic | Teensy `TX` (direct or via isolator) |
| 3 | `TX` (or `TX/SDA`) | 3.3 V logic | Teensy `RX` (direct or via isolator) |
| 4 | `ADC1` | Analog | Unused |
| 5 | `GND` | 0 V | Shared `GND` (or Isolator Side 2 `GND2` if isolated) |
| 6 | `5V` BEC (~1 A shared) | **5.0 V** | **DO NOT CONNECT — cut & insulate** |
| 7 | `3.3V` MCU logic rail | 3.3 V | Unused (or Isolator Side 2 `VDD2` if present and verified) |
| 8* | `ADC3` / reserved *(if 8-pin)* | — | Unused |

---

## 4. Candidate Shopping List *(Hold isolators until zero-cost diagnostics run)*

| Priority | Exact Part / Spec | Qty | Supplier / Search Term | Est. Cost | Why It Matters |
|----------|-------------------|-----|------------------------|-----------|----------------|
| **Owned / Resolved** | **30–60 V → 19 V, 10 A (190 W)** non-isolated waterproof buck converter *(supersedes `IPS-DTD24S198` in Sept 2025 PDF)* | 1× (owned) | Walmart #16994717695 | $0 (owned) | Top end covers 42.0 V full 10S + 45 V regen; **no replacement needed**. Keep 10S floor ≥ 34–35 V for sag margin above 30 V min input. |
| **Buy first (cheap hygiene)** | Resistor kit (`1 kΩ`, `4.7 kΩ`, `10 kΩ`, 1/4 W) + Schottky diode kit (`1N5819` / `BAT54` + `1N4148`) | 1× each | Amazon or DigiKey | ~$15–19 | Pull-ups, current-limiting series resistors, and fallback back-feed blocking. |
| **Buy first (cheap hygiene)** | Ceramic `100 nF` (0.1 µF) + electrolytic `10 µF` (16–25 V) capacitors | Pack | Amazon or DigiKey | ~$3–10 | Local decoupling across Adafruit BNO085 `VIN–GND` and Teensy `3.3V–GND`. |
| **Buy first (reliability)** | Locking JST-PH 2.0 mm pigtails + silicone 24–26 AWG wire + micro-USB cable & strain-relief mounts | 1 set | Amazon | ~$18–26 | Replaces loose DuPont jumpers and strain-relieves micro-USB. |
| **Hold until tests** | **ADuM1201** Dual-Channel Digital Isolator Module (default-HIGH, 1-in/1-out, 2.7–5.5 V — **NOT** `ADuM1200` or default-LOW `ADuM3211`) — *or* **TI `ISO7742DWR`** (default-HIGH; avoid `ISO7742F`) | 2× (or 1×) | ProtoSupplies (`ADUM1201`), Amazon, or DigiKey/Mouser | ~$8–15 | Eliminates UART back-feed in *any* power order and breaks local FSESC↔Teensy ground loop. **Must remove direct 16 AWG GND wire.** Verify FSESC `3.3V` pin exists first. |
| **Hold until tests** | **DSD TECH `SH-G01L`** (or `SH-G01B`, `ADUM3165`, 480 Mbps, **400 mA** out) — *budget:* **`SH-G01A`** (`ADUM3160`, 12 Mbps, 200–400 mA). *Avoid generic 100 mA dongles (Teensy 4.1 + BNO085 estimated ~120 mA, not measured).* | 1× | Amazon | ~$25–55 | Protects laptop USB port and breaks PC AC-ground ↔ 10S ground loops; does **not** stop back-feed when USB is unplugged. |
| **P1 (Battery safety)** | Verified DC-rated main fuse — **Class T** (`20 kA` DC AIC) preferred; size to actual VESC `Battery Current Max` with coordination over branch fuse. *(Littelfuse BF1 MIDI `142.5631.5802` / `04980903ZXT` is 1000 A AIC @ 58 V per product page, but a newer datasheet lists 40–150 A parts at 32 VDC — confirm with Littelfuse before relying on it.)* | 1× holder + spares | DigiKey / Mouser / marine DC supplier | Varies | Protects 10S pack and bus bars against high-current dead shorts. Also check existing 60 A / 10 A fuses are not 32 V automotive parts. |
| **P2 (Safety)** | Latching mushroom E-stop / motor-power cutoff (separate from compute) | 1× | Amazon | ~$15–20 | Kills 10S motor power immediately while keeping compute alive for logs and clean shutdown. |

---

## 5. Audit: Why Back-Feed Wasn't Caught Earlier & What Else Is Missing

### Why back-feed wasn't flagged in earlier docs
- **`power_wiring_diagram_ESC60A_Jetson10A_no_main_fuse.pdf` (Sept 2025):** Power-block diagram only — did not draw signal lines (`UART`, `I2C`, `USB`) or power-sequencing interactions.
- **`docs/hardware/recovery_wiring_guide.md` (April 2026):** Identified **reverse current / back-feed** as a possible failure mode, *but* tried to mitigate it procedurally ("always plug USB in before turning on 10S battery") and recommended **TVS diodes + ferrite beads**, neither of which blocks steady 3.3 V DC back-feed.
- **Unpowered-Teensy reality:** Any USB unplug or drop while 10S is live back-feeds the Teensy `3.3V` rail via `RX1`/`RX2` ESD diodes. On the Jetson AGX Orin, Linux USB takes seconds to boot while the FSESC powers up rapidly, so power sequencing or hardware isolation/back-feed blocking is needed.

### Open items & gaps to verify
1. **19 V buck converter rating (RESOLVED 2026-12-26):** Confirmed unit is **30–60 V → 19 V, 10 A (190 W), non-isolated** (Walmart #16994717695). Keep 10S floor ≥ 34–35 V for sag margin above 30 V min input; note it ties Jetson/Teensy `GND` to 10S `(-)` when untethered.
2. **Main battery fuse:** Omitted in the Sept 2025 diagram — add a verified DC-rated main fuse sized to actual VESC `Battery Current Max`.
3. **Optional 5 V UBEC:** Shown unfused and without a voltage rating; must be `≥ 60 V`-rated, fused (3–5 A), and requires cutting Teensy's `VUSB–VIN` pad if USB is ever attached simultaneously.
4. **INA3221 bus voltage limit:** Listed in inventory, rated **26 V max** — never attach to the 10S rail.
5. **XT90-S vs Nilight switch order:** Ensure the XT90-S is the component making/breaking live capacitor inrush.
6. **VESC UART timeout:** `docs/setup/setup_fsesc_config.md` sets `1000 ms`; lower to `~100 ms` with `0 A` brake current (test wheels raised).
7. **Separate motor-only E-stop & per-cell LiPo alarms:** Add a hardware E-stop and per-cell low-voltage alarms (controlled stop, not abrupt cutoff that drops the robot).
8. **Motor phase wire twisting:** Twist each hub motor's 3 phase wires tightly together.
9. **Adafruit BNO085 `3Vo` dropout check:** Measure `3Vo` under load when `VIN` is fed from Teensy `3.3V` (onboard `AP2112K-3.3` LDO; unmeasured so far).
10. **USB cable strain relief & LiDAR PWM pin:** Strain-relieve micro-USB on the Teensy breakout; per `ldrobot_lidar_ros2/docs/hardware_setup.md`, ground the LD19 PWM pin.

---

## 6. Bench Debugging Quick-Reference

| Symptom | First Check / Measurement | Likely Cause *(label guesses)* | Immediate Action |
|---------|---------------------------|--------------------------------|------------------|
| **IMU LED dim, pale green** (Teensy unresponsive, 10S ON) | Check Teensy Pin 13 LED; briefly measure `Teensy 5V (VUSB)` and `Teensy 3.3V`, then kill 10S. | **VUSB ≈ 0 V:** FSESC UART `TX` back-feed through `RX1`/`RX2` ESD diodes (confirmed hazard when USB is unplugged with 10S ON; rail voltage *not measured*, estimate ~2.3–2.6 V). **VUSB ≈ 5 V, 3.3V low:** possible LDO foldback / latch-up (*hypothesis*). | Kill 10S + USB. Do not treat as proven cause of USB-connected IMU dropouts. Add series resistors / Schottky blocking or `ADuM1201` (remove direct GND wire if isolating). |
| **USB `OSError: [Errno 71]` or `[Errno 5]`** | Check host `dmesg` and test laptop on **battery** (AC unplugged); check micro-USB connector fit. | Loose micro-USB connector/cable bounce, port power drop, or AC-earth ground loop (*unverified*). | Strain-relieve USB cable; check `VUSB` during oscillation; add USB isolator only if `VUSB` stays up while errors persist. |
| **`I2C address not found` at both `0x4B` and `0x4A`** | Measure `VIN`/`3Vo` & `GND` at the Adafruit BNO085 vs Teensy GND; inspect screw clamps on `P17–20`. | Intermittent `VIN`/`GND` wire, loose clamp, browned-out IMU, or wedged I2C bus (*hypotheses*). | Full cold power cycle (remove USB **and** 10S); wiggle-test harness while disarmed. |
| **`IMU COMMUNICATION LOST` → `SPONTANEOUS RESET`** | Check `3Vo` / `3.3V` and `RST` behavior under drive arming; check whether `imu_timeout_diag.patch` logs a forced reset. | Supply/ground ripple, `RST` noise, or intermittent contact (*hypotheses*). | Run mechanical flex test (10S off) before EMI tests; add `100 nF + 10 µF` decoupling; twist 3-phase leads. |
| **`IMU COMMUNICATION LOST` permanently (`MaxLoopUs` drops to ~66 µs)** | Check `H_INTN`, `SDA`, `SCL` levels and try one forced I2C read (per unapplied `imu_timeout_diag.patch`). | Open/intermittent `H_INTN` wire/clamp, stuck `SDA`/`SCL` LOW, or missed reset leaving reports disabled (*hypotheses*). | Full cold power cycle. Diagnose before ordering isolators. |
| **IMU drops out while disarmed (`mot=OFF`)** | Flex/tap IMU harness and Treedix screw clamps (`P17–20`) with 10S OFF. | Intermittent wire, crimp, or screw-clamp contact (*hypothesis*). | Inspect/re-terminate IMU harness and verify adjacent clamps. |
