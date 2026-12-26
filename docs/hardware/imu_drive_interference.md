# IMU and drive interference — troubleshooting record

**Last updated:** 2026-12-26, 5:02 PM CT  
**Status:** Isolation tests point to the IMU’s location on the robot while the drive is active. The root electrical mechanism is not yet split. Balance hold is still blocked until the IMU stays up with the sensor mounted for driving.

This note records what was tested, what those tests rule in or out, and what the next fix has to survive. It is written so another model can review the same facts.

Related hardware notes: [recovery_wiring_guide.md](./recovery_wiring_guide.md).

---

## 1. Problem

The robot can initialize the IMU and stream live roll, pitch, and yaw. When the motors are armed with the FSESC powered and the IMU mounted on the chassis, the BNO085 stops delivering fresh data or resets. Firmware then fail-closes and cuts motor current. The robot never gets a quiet hold.

The observed failure is communication loss or a sensor reset, not only a bad heading. Firmware reads `SH2_ROTATION_VECTOR`, which uses the magnetometer, so magnetic noise can also spoil yaw. The crash that disarms the motors is the missing or reset IMU.

Firmware timeout: if no new rotation vector arrives for 100 ms, `safetyCutoffActive` becomes true and motor output is forced off.

---

## 2. Hardware that matters for this fault

| Item | Fact | Source |
|---|---|---|
| Controller | Teensy 4.1 | Project wiring |
| IMU in the latest tests | Adafruit BNO085 breakout, I2C, 400 kHz | Operator swap on 2026-12-26 after the GY-BNO085 clone kept resetting |
| Earlier IMU | Teyleten / GY-BNO085 clone. SPI was abandoned because `ADO` is not routed to chip MISO | `docs/delivery/2/prd.md` |
| INT pin on the operator laptop | Pin 20, after Teensy breakout pin 16 broke | Laptop firmware edit, 2026-12-26. Repo `main` still has `BNO085_INT_PIN = 16` |
| INT pull-up | 10 kΩ added. Measured about 9.88–9.95 kΩ from INT to 3.3 V | Operator meter readings |
| Motor controller | Documented as Flipsky Dual Mini FSESC 6.7 | Handoff notes and wiring guide. Some setup docs say FSESC 6.7 Pro |
| Dual Mini rating | 70 A continuous and 200 A peak per channel, 14–60 V | [Flipsky comparison](https://flipsky.net/blogs/vesc-tool/the-differences-between-dual-fsesc6-7-plus-dual-mini-fsesc6-7-dual-fsesc6-7) |
| Single FSESC 6.7 Pro rating, if that is the board actually installed | 60 A continuous, 150 A peak, 8–60 V | [Flipsky product page](https://flipsky.net/products/flipsky-fsesc-6-7-pro-based-upon-vesc6-with-aluminum-case-and-anti-spark-switch-with-heat-sink) |
| Motors | Gyroor 6.5 inch hoverboard hubs, 30 poles in the wiring guide | `docs/hardware/recovery_wiring_guide.md` |
| Typical Gyroor 6.5 inch motor power | About 200–350 W per wheel at 36 V, depending on model | Gyroor model listings. The exact wattage of these two motors is not recorded in the repo |
| Balance current limit in these tests | 0.5 A, later set to 0.0 A for the zero-current arm check | Firmware default and operator GUI changes |
| Chassis size | About 400 mm wheelbase, 165 mm wheels | `docs/delivery/5/tasks.md` URDF notes |

The drive hardware can move far more current than the 0.5 A balance limit. The IMU still failed at that small limit when it was mounted on the robot.

Power order remains: Teensy USB first, then the 10S battery. Powering the FSESC first can back-feed unpowered Teensy pins.

---

## 3. What changed on 2026-12-26

These steps were done before the isolation tests:

1. GY-BNO085 INT-to-VCC measured 128 kΩ. A 10 kΩ pull-up was added. Later INT-to-3.3 V readings were about 9.9 kΩ.
2. The clone still reset when the FSESC was powered and the motors were armed.
3. With the FSESC unpowered, one run stayed armed about 51 seconds with no IMU dropout (`robot_log_20261226_102639.txt`).
4. The IMU was replaced with the Adafruit BNO085. Mounting holes differ. INT was moved to Teensy pin 20 on the laptop firmware.
5. The Adafruit board also lost communication after an armed powered run (`robot_log_20261226_162749.txt`, about 21.6 seconds armed, then frozen telemetry).

Replacing the clone did not remove the fault. The 10 kΩ pull-up did not remove the fault.

---

## 4. Isolation tests

Logs live on the operator laptop under `tuning_code/logs/`. They are not all committed to this repo.

| Test | Condition | Log | Result |
|---|---|---|---|
| Unpowered drive | FSESC battery off, motors armed | `robot_log_20261226_102639.txt` | Armed about 51 s. No IMU dropout. Firmware, I2C, and UART can run when the power stage is dead. |
| Test 1 | 10S on, motors disarmed | `robot_log_20261226_163531_test1_10S_disarmed.txt` | About 42 s. No `IMU COMMUNICATION LOST`, no `BNO085 RESET`. Operator reported motors disarmed. The file started mid-session and does not print a disarmed line. |
| Test 2 | 10S on, `MaxI=0.0`, operator says motors were armed | `robot_log_20261226_163748_test2_10S_maxI0.txt` | About 85 s. `MaxI=0.0`, Left/Right stayed 0.00, no IMU loss or reset. The file does not contain `char: 'o'` or `Motor Output: ENABLED`. Treat the arm as operator-reported, not log-proven. |
| Test 3 | IMU about a foot off the robot, connected only by power and data wires. Motors driven. | `robot_log_20261226_164653_test3_imu_off_robot.txt` | 4:46:53–4:48:36 PM CT. No IMU loss, no BNO reset. Roll and pitch stayed live. From 4:46:56 to 4:47:44 PM CT, `MaxI=0.5` and current reached 0.50 A. Operator confirmed the wheels were turning. After logging stopped, operator raised max current and spun the wheels with no IMU failure. That later spin is operator-reported. The log’s three `Motor Output: ENABLED` lines all occur after `MaxI` was set to 0.0 at 4:47:44 PM CT. |

A newer laptop log, `robot_log_20261226_165409.txt` (4:54:09–4:54:42 PM CT), has not been reviewed in this note.

### How to read Test 3

Dry-run firmware still logs the commanded Left/Right current while disarmed. Nonzero current in the log is not by itself proof that the VESCs were being driven. The operator seeing the wheels turn is the evidence that output was on during the 0.5 A part of Test 3.

Test 3 kept the same IMU power and data wires and made that cable longer. The failure disappeared when the IMU body left the chassis.

---

## 5. What the tests currently support

**Supported**

- The IMU, Teensy, and firmware can run when the FSESC power stage is off.
- Battery on, with motors disarmed, did not drop the IMU in Test 1.
- The fault follows drive activity with the IMU mounted on the robot.
- Moving the IMU body off the robot, while leaving it on its power and data wires, stopped the crash even while the wheels were driven.
- The GY-BNO085 clone is not the only board that fails. The Adafruit BNO085 failed the same on-robot powered arm condition.
- A large wheel current is not required. Earlier Dec 24 arms reset at about 0.0–0.1 A commanded current. Arming starts continuous VESC current writes, and the controller begins switching.

**Not yet separated**

Moving the IMU a foot away reduces all of these at the sensor at once:

- magnetic field from the hub motors
- magnetic field and switching noise from phase-wire and FSESC current
- ground bounce or 3.3 V noise at the IMU mount
- vibration of the IMU board

The long IMU cable is a weaker suspect, because Test 3 kept that cable and the IMU stayed up. A short section of IMU wiring that used to sit in the motor bay is still possible.

**Ruled down, not erased**

- Firmware loop timing alone. The unpowered armed run stayed up.
- A missing INT pull-up as the whole cause. The pull-up was corrected and the resets continued.
- “Replace the IMU” as the whole cause. The Adafruit board failed on the robot and then ran cleanly off the robot.

---

## 6. What this is leading to

The next hardware goal is an IMU mount the small chassis can actually use, not a generic 6–8 inch rule.

On this robot the practical mount is the highest center point the frame allows, as far as possible from the Dual Mini and from both phase-wire bundles. The IMU cable should stay short, twisted, and away from the motor leads. Each motor’s three phase wires should be twisted together. The battery pair should be twisted. The IMU board should be mounted rigidly, off a panel that shakes with the wheels.

Because the chassis is short, the real minimum distance has to be measured:

1. Hold the IMU off the robot at about 8 inches, then 6, then 4, then 3, then on the planned mount.
2. At each distance, repeat the powered armed run with the wheels able to turn.
3. Keep the first distance that stays clean for at least 30 seconds with live IMU data and no reset.

If communication still drops, split electrical from magnetic next:

- Watch 3.3 V and ground at the IMU during arm.
- A reset or timeout points at supply, ground, reset, or I2C.
- A heading error while the chip keeps reporting points more at the magnetometer.

A later firmware option, only after the reset is gone, is `SH2_GAME_ROTATION_VECTOR` for balance. That report does not use the magnetometer, so it can protect yaw from motor fields. It will not fix a sensor that is resetting.

Do not raise `IMU_DATA_TIMEOUT_MS` to hide this. The sensor is stopping. A longer timeout would keep driving on a stale angle.

### Wood decks versus aluminum decks

The current prototype uses wood decks. The planned chassis uses a 3 mm aluminum bottom plate, with the top plate still undecided between aluminum and Lexan. See `robotics_design_methodology.md` and PBI 6.

Changing the deck material alone is unlikely to clear this fault. Test 3 changed IMU distance, and the IMU stayed up. Wood versus aluminum was not the variable.

Aluminum can help with high-frequency electric-field noise if the plate is bonded as a quiet shield or ground plane and the IMU wiring stays off the noisy side. Aluminum does not block the low-frequency magnetic field from the hub-motor magnets or from motor current. A 3 mm aluminum deck is far thinner than the thickness needed to attenuate those low-frequency fields.

The aluminum rebuild helps only if it also changes layout: power stage and phase wires on the lower deck, IMU on a higher quiet deck, phase wires twisted and kept away from the IMU cable, and the IMU ground not tied into a noisy motor-current return. If the IMU stays in the same bay, next to the FSESC and phase bundle, expect the same resets.

---

## 7. Brief for Antigravity, Claude, or ChatGPT

Paste from here down.

```text
You are reviewing a hardware fault on a small two-wheel balancing robot. Propose fixes that can fit this chassis. Separate facts from guesses. Rank solutions. Do not recommend raising the 100 ms IMU timeout, changing PID gains, or disabling the fail-closed motor cutoff.

Robot:
- Teensy 4.1 balance controller, BNO085 over I2C at 400 kHz
- Firmware reads SH2_ROTATION_VECTOR and calibrated gyro
- Dual Flipsky FSESC 6.7 class controllers, UART current control
- Two 6.5 inch hoverboard hub motors, 10S battery
- Dual Mini FSESC 6.7 is rated 70 A continuous / 200 A peak per channel
- Typical 6.5 inch hoverboard motors are about 200-350 W each; exact wattage of these motors is unknown
- Test current limit was 0.5 A
- Wheelbase about 400 mm

Fault:
- IMU streams normally when disarmed or when the FSESC is unpowered
- With the IMU mounted on the robot, FSESC powered, and motors armed, the BNO085 loses communication or resets
- Firmware then cuts motor current
- The symptom is a reset or timeout, not only a bad yaw

Already tried:
- 10 kOhm INT pull-up, measured about 9.9 kOhm
- Adafruit BNO085 replacement; it also failed on the robot
- INT moved from Teensy pin 16 to pin 20 on the laptop firmware

Isolation results on 2026-12-26:
- FSESC unpowered, armed: IMU stayed up about 51 s
- 10S on, disarmed: IMU stayed up about 42 s
- 10S on, MaxI=0.0, operator says armed: IMU stayed up about 85 s; the log does not prove the arm
- IMU about 1 foot off the robot, only power and data wires connected, wheels turning: IMU stayed up; operator later spun the wheels at higher current with no failure

Question:
The chassis is too small for a casual 6-8 inch keep-out. What exactly is the most likely coupling path, and where and how should the IMU and wiring be mounted so the sensor stays up while the motors drive?

Please return:
1. Most likely cause, and what evidence would falsify it
2. A mount and wiring plan that fits a ~400 mm wheelbase
3. The next two measurements or A/B tests
4. Fixes you would not do yet
```

---

## 8. Open items

- Confirm whether the installed controller is the Dual Mini or two single FSESC 6.7 Pro boards.
- Record the motor nameplate wattage.
- Review `robot_log_20261226_165409.txt` if that run was the higher-current spin.
- Bring the laptop INT-pin change (`BNO085_INT_PIN = 20`) back into the repo when that firmware is the one being flashed.
- After a mount survives the distance walk-back, retest a quiet balance hold before any gain change.
- After the aluminum decks are installed, repeat the powered armed IMU test before treating the deck material as a fix.
- Top-plate material is still open: 6 mm Lexan versus 3 mm aluminum.
