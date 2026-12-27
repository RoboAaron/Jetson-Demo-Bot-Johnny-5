# Power & Logic Architecture — Johnny-5 Self-Balancing Robot

**Date:** 2026-12-26  
**Purpose:** Single-page hardware reference for power distribution, logic/signal wiring, galvanic isolation, known design gaps, and bench debugging.  
**Sources:** `power_wiring_diagram_ESC60A_Jetson10A_no_main_fuse.pdf`, `robotics_inventory_costs.md`, `robotics_project_overview.md`, `docs/hardware/recovery_wiring_guide.md`, `docs/delivery/JETSON_SETUP_CURRENT_STATE.md`, `ldrobot_lidar_ros2/docs/hardware_setup.md`, `esp32/ps3_bridge/ps3_bridge.ino`, and `teensy_balance_cascaded/teensy_balance_cascaded.ino`.  
**Related:** [troubleshooting_20261226_imu_backfeed_emi.md](./troubleshooting_20261226_imu_backfeed_emi.md) (2026-12-26 logs, red-team analysis, alternatives, and pre-purchase checks).

> [!WARNING]
> Two hardware issues require attention before full autonomous/on-robot operation:
> 1. **Confirmed UART back-feed path:** The Dual Mini FSESC6.7 Pro UART TX lines drive 3.3 V into an unpowered Teensy 4.1 over `RX1`/`RX2`, back-powering the Teensy `3.3V` rail (~2.5 V, dim pale green IMU LED) and locking up the Teensy/BNO085 whenever USB power blips or drops while the 10S pack is on.
> 2. **Verify 19 V buck input rating:** The `IPS-DTD24S198` listed in the original power diagram is rated for **9–40 VDC input**, while a fully charged 10S LiPo sits at **42.0 V** (and regenerative braking can spike higher). Verify the label on your physical unit before powering it from a full 10S pack.

---

## 1. System Overview & Physical Deck Layout

| Deck | Components | Role & EMI Notes |
|------|------------|------------------|
| **Lower Deck** | 2× HRB 5S 5000 mAh 100C LiPo (series = 10S, 30.0–42.0 V), XT90-S anti-spark, Nilight 90015A battery switch, RECOIL BPG4 / DS21-516 150 A bus bars, Flipsky Dual Mini FSESC6.7 Pro (50 A), 2× Gyroor 6.5" 36 V hub motors (16 AWG 3-phase + Hall) | High-current, high-dI/dt switching domain. Keep motor phase leads tightly twisted together to minimize radiated magnetic loops. |
| **Middle Deck** | Branch fuses (60 A ESC, 10 A compute), 19 V buck converter, NVIDIA Jetson AGX Orin Dev Kit | Grounded aluminum chassis plate between lower and upper decks acts as an EMI shield. |
| **Upper Deck / Mast** | PJRC Teensy 4.1 (on Treedix breakout), Teyleten Robot GY-BNO085 IMU (rigid mount, < 15 cm from Teensy), plus USB sensors: LDROBOT STL-19P LiDAR, Luxonis OAK-D Pro, ReSpeaker mic array, ESP32 PS3 bridge | Low-voltage logic & sensing domain. Keep Teensy and BNO085 physically together with short I2C leads; place longer cable runs on the isolated 115.2 kbaud UART lines. |

---

## 2. Full Power Distribution Diagram

### 2.1 Mermaid Block Diagram

```mermaid
flowchart LR
    BAT["2x 5S 5000mAh LiPo in Series (10S: 30.0V-42.0V, 37.0V nom)"]
    MFUSE["RECOMMENDED: 80A-100A ANL/MIDI Main Fuse (missing in original)"]
    SHUT["XT90-S Anti-Spark + Nilight 90015A Switch"]
    BUS["RECOIL 150A Bus Bars (BPG4 / DS21-516)"]

    F60["60A Slow-Blow Fuse (12 AWG short run)"]
    ESC["Flipsky Dual Mini FSESC6.7 Pro (50A dual)"]
    MOTL["Left 6.5in Hub Motor (36V, 16 AWG 3-ph + Hall)"]
    MOTR["Right 6.5in Hub Motor (36V, 16 AWG 3-ph + Hall)"]

    F10["10A Fuse (16-18 AWG)"]
    BUCK["19V Buck: IPS-DTD24S198 (CHECK: 9-40V spec vs 42V 10S)"]
    JET["NVIDIA Jetson AGX Orin Dev Kit (19V @ 8A)"]

    UBEC["Optional 5V UBEC (needs 3-5A fuse & 45-60V input rating)"]
    TEENSY["Teensy 4.1 (USB 5V power; cut VUSB-VIN if using UBEC)"]
    IMU["GY-BNO085 IMU (3.3V from Teensy + local decoupling)"]
    USBPER["USB Peripherals: OAK-D Pro, LD19 LiDAR (~200mA), ESP32, ReSpeaker"]

    ISO["Galvanic Isolation Boundary (ADuM1201 x2 or ISO7742)"]

    BAT --> MFUSE --> SHUT --> BUS
    BUS --> F60 --> ESC
    ESC --> MOTL
    ESC --> MOTR
    ESC -. "FSESC COMM 3.3V & GND (Side 2 only, NEVER 5V BEC)" .-> ISO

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
   [80-100A ANL/MIDI]          │        <-- RECOMMENDED main fuse (not in Sept 2025 PDF)
        │                      │
   [XT90-S Anti-Spark]         │        <-- Must be the last-to-connect / make-break spark guard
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
  │ Mini    │ │ 19V @ 8A  │ │ CAUTION: must be rated    │
  │ FSESC   │ │ CAUTION:  │ │ >= 45-60V input!          │
  │ 6.7 Pro │ │ check max │ │ If feeding Teensy VIN,    │
  │         │ │ input V   │ │ CUT VUSB-VIN pad on       │
  │ (L) (R) │ │ vs 42V!   │ │ Teensy 4.1 underside!     │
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
                 └──► 3.3V regulator (250mA max) ──► [100nF + 10uF] ──► GY-BNO085 IMU

  GROUND DOMAINS (with VESC UART digital isolators installed):
    • High-Current Domain: Battery(-) ── Bus Bar(-) ── FSESC GND ── Isolator Side 2 GND
    • Logic Domain:        Jetson/PC USB GND ── Teensy GND ── BNO085 GND ── Isolator Side 1 GND
    • Chassis plate:       Single-point bond only (avoid forming a ground loop through USB!)
```

> [!CAUTION]
> **Power Safety Notes:**
> - **INA3221 Voltage Limit:** The `HiLetgo INA3221` sensors in inventory are rated for **26 V max** bus voltage. **Never** wire them across the 10S pack (30–42 V). Only use them on the 19 V Jetson rail, a 5 V rail, or a single 5S pack (≤ 21 V).
> - **Anti-Spark Order:** An `XT90-S` anti-spark connector only suppresses the inrush spark if it makes contact *while the Nilight switch is already ON*. If you plug in the XT90-S first and flip the Nilight switch second, the switch contacts absorb the full capacitor inrush arc.
> - **USB + UBEC Conflict:** Never feed external 5 V into Teensy `VIN` while USB is connected unless you cut the `VUSB–VIN` solder bridge on the underside of the Teensy 4.1.
> - **Non-Isolated 19 V Buck Ground Path:** On the untethered robot, a non-isolated 19 V buck converter ties Jetson/Teensy `GND` back to 10S Battery `(-)`. UART digital isolators still 100% block UART back-feed and break the *local* FSESC↔Teensy signal ground loop, but do **not** provide full galvanic isolation between traction and compute domains unless the Jetson DC-DC converter is also isolated.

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

    subgraph IMUBUS["Short I2C Bus (under 15 cm, twisted with GND)"]
        IMU["GY-BNO085 IMU (0x4B primary / 0x4A alt, I2C 400 kHz, 200Hz RV + 100Hz Gyro)"]
    end

    subgraph ISOLATION["Galvanic Isolation (115,200 baud UART, zero back-feed)"]
        ISO1["ADuM1201 #1 or ISO7742 Ch1-2 (Left VESC UART)"]
        ISO2["ADuM1201 #2 or ISO7742 Ch3-4 (Right VESC UART)"]
    end

    subgraph FSESC["Flipsky Dual Mini FSESC6.7 Pro (10S Powered Domain)"]
        VL["Left VESC COMM (STM32F4, 3.3V logic, TX/RX/GND/3.3V)"]
        VR["Right VESC COMM (STM32F4, 3.3V logic, TX/RX/GND/3.3V)"]
    end

    HOST -- "USB (with ADuM3160/4160 on PC bench)" --> TEENSY
    HOST -- "USB" --> LIDAR
    HOST -- "USB 3" --> OAKD
    HOST -- "USB" --> ESP32
    HOST -- "USB" --> MIC
    PS3 -. "BT" .-> ESP32

    TEENSY <-- "Pins 18 SDA0 / 19 SCL0" --> IMU
    TEENSY -- "Pin 17 RST (active-low)" --> IMU
    IMU -- "Pin 20 H_INTN (10k ext pull-up)" --> TEENSY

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
                                               │ USB (use ADuM3160/4160 USB isolator on PC bench!)
                                               ▼
  ┌──────────────────────────┐  ┌────────────────────────────────┐
  │     GY-BNO085 IMU        │  │    Teensy 4.1 (Treedix Brkout) │
  │  Keep < 15 cm from Teensy│  │                                │
  │                          │  │  Pin 13 (LED) ── onboard HIGH  │
  │  VCC ◄── 3.3V ─┬─────────┼──┤  3.3V (250mA max)              │
  │        [100nF] │ [10uF]  │  │  GND  ──────────────────┐      │
  │  GND ──────────┴─────────┼──┤  GND                    │      │
  │  SDA ◄───────────────────┼──┤  Pin 18 (SDA0)          │      │
  │  SCL ◄───────────────────┼──┤  Pin 19 (SCL0)          │      │
  │  RST ◄───────────────────┼──┤  Pin 17 (active-low)    │      │
  │  INT ───┬────────────────┼──┤  Pin 20 (H_INTN)*       │      │
  │      [10kΩ] to 3.3V      │  │  Pin 15 (INPUT_PULLUP)  │      │
  │  PS0/PS1: float or GND   │  │                         │      │
  │  Addr: 0x4B (alt 0x4A)   │  │  Pin 0  (RX1) ◄──┐      │      │
  └──────────────────────────┘  │  Pin 1  (TX1) ──┐│      │      │
                                │  Pin 7  (RX2) ◄─┼┼──┐   │      │
   *Uncommitted firmware edit   │  Pin 8  (TX2) ──┼┼─┐│   │      │
    changed INT from Pin 16→20  └─────────────────┼┼─┼┼───┼──────┘
                                                  ││ ││   │
                                   Teensy 3.3V ───┼┼─┼┼───┼──┐
                                                  ││ ││   │  │
                     ┌────────────────────────────┴┴─┴┴───┴──┴────────────────────────────┐
                     │          GALVANIC ISOLATION BARRIER (RECOMMENDED)                  │
                     │                                                                    │
                     │   Side 1 (Teensy Domain)      ║   Side 2 (FSESC Domain)            │
                     │   VDD1 = Teensy 3.3V          ║   VDD2 = FSESC COMM 3.3V (NOT 5V!) │
                     │   GND1 = Teensy GND           ║   GND2 = FSESC COMM GND            │
                     │                               ║                                    │
                     │   [ADuM1201 #1] (Left VESC)   ║                                    │
                     │     Pin 1 TX1 ──► VIA ────────╫───► VOA ──► Left FSESC RX          │
                     │     Pin 0 RX1 ◄── VOB ────────╫───◄ VIB ◄── Left FSESC TX          │
                     │                               ║                                    │
                     │   [ADuM1201 #2] (Right VESC)  ║                                    │
                     │     Pin 8 TX2 ──► VIA ────────╫───► VOA ──► Right FSESC RX         │
                     │     Pin 7 RX2 ◄── VOB ────────╫───◄ VIB ◄── Right FSESC TX         │
                     │                               ║                                    │
                     │   (Alternative: single 4-ch ISO7742 / ADuM1402 for both VESCs)     │
                     └───────────────────────────────╫────────────────────────────────────┘
                                                     ║
                                       [Flipsky Dual Mini FSESC6.7 Pro]
                                       • COMM 5V BEC pin: CUT / DO NOT CONNECT
                                       • Verify 3.3V / TX / RX / GND with multimeter!
```

### 3.3 Fallback Bench Fix (Non-Isolated Zero-Back-Feed Diode Circuit)

If waiting for digital isolators, this prevents FSESC `TX` from back-feeding an unpowered Teensy (does **not** break the ground loop):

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

- When **FSESC TX = 3.3 V** and Teensy is **OFF (0 V)**: diode is reverse-biased → **0 µA** flows into Teensy.
- When **FSESC TX = 0 V** and Teensy is **ON**: diode pulls Teensy RX to ~0.3 V (Schottky) or ~0.6 V (1N4148), safely below Teensy 4.1's `0.99 V` logic-low threshold.

### 3.4 Teensy 4.1 Pin Assignment Table

| Teensy Pin | Signal / Constant | Direction | Connects To | Notes |
|------------|-------------------|-----------|-------------|-------|
| `Pin 0` | `Serial1 RX1` | IN | Left FSESC `TX` (via isolator) | 115,200 baud |
| `Pin 1` | `Serial1 TX1` | OUT | Left FSESC `RX` (via isolator) | 115,200 baud |
| `Pin 7` | `Serial2 RX2` | IN | Right FSESC `TX` (via isolator) | 115,200 baud |
| `Pin 8` | `Serial2 TX2` | OUT | Right FSESC `RX` (via isolator) | 115,200 baud |
| `Pin 13` | `LED_BUILTIN` | OUT | Onboard LED | Driven solid `HIGH` in `setup()` |
| `Pin 15` | Unused | IN_PULLUP | — | Pulled up in `setup()` to reduce coupling near I2C |
| `Pin 17` | `BNO085_RST_PIN` | OUT | GY-BNO085 `RST` | Active-low; held LOW until power/VESCs settle |
| `Pin 18` | `Wire SDA0` | BIDIR | GY-BNO085 `SDA` | 400 kHz I2C; keep < 15 cm, twisted with GND |
| `Pin 19` | `Wire SCL0` | BIDIR | GY-BNO085 `SCL` | 400 kHz I2C; keep < 15 cm, twisted with GND |
| `Pin 20` | `BNO085_INT_PIN` | IN | GY-BNO085 `H_INTN` | Active-low, external 10 kΩ pull-up to 3.3 V *(uncommitted change from Pin 16)* |
| `3.3V` | Regulated out | OUT | BNO085 `VCC` + Isolator Side 1 `VDD1` | 250 mA max from Teensy TLV75733P LDO |
| `GND` | Logic ground | — | BNO085 `GND` + Isolator Side 1 `GND1` | Separated from motor ground by isolator |
| `USB` | CDC serial + 5 V | BIDIR | Jetson AGX Orin / Dev PC | 2,000,000 baud (`/dev/ttyACM0`) |

### 3.5 Standard Flipsky Dual Mini FSESC6.7 Pro COMM Port Reference

*(JST-PH 2.0 mm, 7- or 8-pin depending on revision. **Always verify every pin with a multimeter before connecting** — Flipsky pin order and wire colors vary across batches.)*

| Pin # | Typical Function | Voltage | Connection |
|-------|------------------|---------|------------|
| 1 | `ADC2` | Analog | Unused |
| 2 | `RX` (or `RX/SCL`) | 3.3 V logic | Isolator Side 2 `VOA` (from Teensy `TX`) |
| 3 | `TX` (or `TX/SDA`) | 3.3 V logic | Isolator Side 2 `VIB` (to Teensy `RX`) |
| 4 | `ADC1` | Analog | Unused |
| 5 | `GND` | 0 V | Isolator Side 2 `GND2` |
| 6 | `5V` BEC (~1 A shared) | **5.0 V** | **DO NOT CONNECT — cut & insulate** |
| 7 | `3.3V` MCU logic rail | 3.3 V | Isolator Side 2 `VDD2` |
| 8* | `ADC3` / reserved *(if 8-pin)* | — | Unused |

---

## 4. Recommended Shopping List

| Priority | Exact Part / Spec | Qty | Supplier / Search Term | Est. Cost | Why It Matters |
|----------|-------------------|-----|------------------------|-----------|----------------|
| **P0 (Back-feed + ground loop)** | **ADuM1201** Dual-Channel Digital Isolator Module (1-in / 1-out, 2.7–5.5 V — **NOT** ADuM1200) — *or* DIY **TI `ISO7742DWR`** (4-ch, 2-in/2-out) + SOIC-16 adapter | 2× (or 1×) | ProtoSupplies (`ADUM1201`), Amazon (`"ADUM1201 digital isolator module"` / `"CJMCU-1201"`), or DigiKey/Mouser (`ISO7742DWR`) | ~$8–15 | Eliminates UART back-feed in *any* power order **and** breaks the local FSESC ↔ Teensy ground loop. |
| **P0 (Bench safety)** | **DSD TECH `SH-G01L`** (or `SH-G01B`, `ADUM3165`, 480 Mbps High-Speed, **400 mA** out) — *budget:* **`SH-G01A`** (`ADUM3160`, 12 Mbps, 200–400 mA). *Avoid generic 100 mA dongles (Teensy 4.1 + BNO085 draw ~120 mA).* | 1× | Amazon (`"DSD TECH SH-G01L"` / `"SH-G01A"`) | ~$25–55 | Protects laptop USB port during bench tuning and breaks PC AC-ground ↔ 10S ground loops. |
| **P0 (Verify first!)** | **Idealplusing `NP-DTD48S1910`** / **`IPS-DTD30-60S1910`** or equivalent **30–60 V → 19 V, 10 A** waterproof buck *(only if physical `IPS-DTD24S198` label shows 40 V max or less)* | 1× | Amazon (`"36V 48V to 19V 10A buck converter 30-60V"`) | ~$25–40 | Prevents over-voltage damage to the buck / Jetson when the 10S LiPo is fully charged (42.0 V) or regenerating. |
| **P1 (Battery safety, true 58 V DC)** | Littelfuse BF1 58 V MIDI Fuse: **`142.5631.5802`** (80 A) or **`142.5631.6102`** (100 A) + 58 V Holder **`04980903ZXT`** (mounting tabs) or **`04980921GXM5`** *(avoid 32 V car-audio fuses!)* | 2× fuses + 1× holder | DigiKey / Mouser (exact MPNs) | ~$14–18 | Protects the 10S pack and bus bars against a dead short before branch fuses with a real 58 V DC arc rating. |
| **P1 (Debug & local rails)** | Resistor kit (`1 kΩ`, `4.7 kΩ`, `10 kΩ`, 1/4 W) + Schottky diode kit (`1N5819` / `BAT54` + `1N4148`) | 1× each | Amazon (`"BOJACK Schottky diode assortment 1N5819"`) or DigiKey | ~$15–19 | Pull-ups, current-limiting resistors, and fallback back-feed blocking. |
| **P1 (IMU rail stability)** | Ceramic `100 nF` (0.1 µF) + electrolytic `10 µF` (16–25 V) capacitors | Pack | Amazon or DigiKey | ~$3–10 | Mount directly across GY-BNO085 `VCC–GND` and Teensy `3.3V–GND`. |
| **P2 (Reliability)** | Locking JST-PH 2.0 mm 7/8-pin pre-crimped pigtails + silicone 24–26 AWG wire + micro-USB right-angle/braided cable & zip-tie strain-relief mounts | 1 set | Amazon | ~$18–26 | Replaces loose DuPont jumpers on IMU & VESC harnesses; keeps I2C < 15 cm and strain-relieves micro-USB. |
| **P2 (Safety)** | Latching mushroom E-stop / motor-power cutoff (separate from compute) | 1× | Amazon | ~$15–20 | Lets you kill 10S motor power immediately while keeping Jetson/Teensy alive for logs and shutdown. |

---

## 5. Audit: Why Back-Feed Wasn't Caught Earlier & What Else Is Missing

### Why back-feed wasn't flagged in earlier docs
- **`power_wiring_diagram_ESC60A_Jetson10A_no_main_fuse.pdf` (Sept 2025):** Power-block diagram only — didn't draw signal lines (`UART`, `I2C`, `USB`) or power-sequencing interactions.
- **`docs/hardware/recovery_wiring_guide.md` (April 2026):** Actually identified **reverse current / back-feed** as failure mode #3 when the first Teensy died, *but* tried to mitigate it **procedurally** ("always plug USB in before turning on 10S battery") and specified **TVS diodes + ferrite beads**.
  - **TVS diodes** only clamp *over-voltage spikes* (> 3.6 V) — they do nothing against steady 3.3 V DC back-feed.
  - **Ferrite beads** only attenuate *high-frequency EMI* — they are near-short circuits at DC.
  - **Procedural ordering fails in practice:** Any vibration-induced USB blip (`Errno 71` / `Errno 5`) drops Teensy 5 V *while* 10S is still live, immediately entering the back-fed zombie state. And once running on the **Jetson AGX Orin**, Jetson Linux takes 15–30 seconds to boot USB while the FSESC powers up in milliseconds — so hardware isolation is mandatory.

### What else is missing or needs verification
1. **19 V buck converter over-voltage margin:** `IPS-DTD24S198` is rated **9–40 VDC** input vs **42.0 V** full 10S charge (plus regen spikes). Check your physical unit's label immediately.
2. **Main battery fuse:** Omitted in the Sept 2025 diagram — add an 80–100 A ANL/MIDI fuse directly off the 10S battery positive lead.
3. **Optional 5 V UBEC:** Shown unfused and with no voltage rating; must be ≥ 45–60 V rated, fused (3–5 A), and requires cutting Teensy's `VUSB–VIN` pad if USB is ever attached simultaneously.
4. **INA3221 bus voltage limit:** Listed in inventory, rated **26 V max** — never attach to the 10S rail.
5. **XT90-S vs Nilight switch order:** Ensure the XT90-S is the component making/breaking live capacitor inrush (or add a pre-charge resistor across the switch).
6. **Separate motor-only E-stop:** Currently no way to kill motor power without risking a Jetson/USB power drop.
7. **Motor phase wire twisting & shielding:** Twist the 3 phase wires tightly for each hub motor to minimize magnetic field coupling into the chassis and IMU.
8. **GY-BNO085 onboard LDO dropout check:** Inspect the breakout board's regulator marking (e.g., `662K`, `AMS1117`). If `VCC` goes through an onboard 3.3 V LDO and is fed by Teensy `3.3V`, LDO dropout leaves minimal brownout margin for the BNO085.
9. **USB cable strain relief:** Anchor the Teensy micro-USB cable firmly to the chassis/Treedix breakout so balancing oscillations cannot momentarily disconnect USB.
10. **LiDAR PWM pin check:** Per `ldrobot_lidar_ros2/docs/hardware_setup.md`, confirm the LD19 PWM pin is grounded for stable operation.

---

## 6. Bench Debugging Quick-Reference

| Symptom | First Check / Measurement | Likely Cause | Immediate Fix |
|---------|---------------------------|--------------|---------------|
| **IMU LED dim, pale green** (Teensy unresponsive) | Check Teensy Pin 13 LED & measure `Teensy 5V (VUSB)` and `Teensy 3.3V` (briefly, then kill 10S). | **VUSB ≈ 0 V, 3.3V ≈ 2.4–2.6 V:** FSESC UART TX back-feed after USB drop. **VUSB ≈ 5 V, 3.3V ≈ 2.0–2.5 V:** LDO foldback / CMOS latch-up. | Kill 10S + USB immediately. Install **ADuM1201 / ISO7742** isolators (or temporary diode + 4.7 kΩ). Strain-relieve USB cable. |
| **USB `OSError: [Errno 71]` or `[Errno 5]`** | Check host `dmesg` for USB disconnect/over-current; try laptop on **battery** (unplugged from AC). | Loose micro-USB connector during vibration, or AC-grounded laptop ↔ 10S ground loop tripping USB port. | Add strain relief + **ADuM3160/4160 USB isolator** + isolate VESC UARTs. |
| **`I2C address not found` at both `0x4B` and `0x4A`** | Check `IMU VCC` & `IMU GND` right at the IMU board vs Teensy GND; verify `PS0`/`PS1` are floating or GND. | Browned-out/back-fed IMU, open/intermittent `VCC`/`GND` wire, or wedged I2C bus (needs full power cycle — remove USB **and** 10S). | Full cold power cycle; inspect/re-solder IMU harness; check breakout LDO marking. |
| **`IMU COMMUNICATION LOST` → `SPONTANEOUS RESET` ~30–80 ms later** | Check if `RST` line picks up noise or `3.3V` dips when motors drive current. | Noise/brownout on BNO085 `3.3V` or `RST` line (common when IMU sits unshielded near FSESC/phase wires). | Add `100 nF` + `10 µF` at BNO085; move Teensy+IMU away from FSESC; twist 3-phase motor wires; isolate UARTs. |
| **`IMU COMMUNICATION LOST` permanently (`MaxLoopUs` drops to ~66 µs)** | `H_INTN` stays HIGH forever; check IMU LED brightness and `3.3V` at IMU. | BNO085 / I2C bus wedged without clean reset (e.g., clock-stretch lockup or rail dip). | Full power cycle (USB + 10S). Check `H_INTN` pull-up (10 kΩ to 3.3 V) and keep I2C < 15 cm. |
| **IMU drops out while `mot=OFF` (disarmed) during tilting** | Gently flex/wiggle the IMU cable and connectors while streaming telemetry. | Intermittent wire/crimp/DuPont jumper on `VCC`, `GND`, `SDA`, `SCL`, `RST`, or `H_INTN`. | Replace DuPont jumpers with soldered or locking JST connections. |
