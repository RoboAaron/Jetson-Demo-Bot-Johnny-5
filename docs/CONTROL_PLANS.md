# Control plans: stuck wheels, heading, and Jetson driving

_Written 2026-12-28. Plans only: nothing on this page is built unless it says so._

Do these after the floor test shows the robot can stop itself. Numbers marked **(start)** are starting guesses
to be set from 500 Hz recordings. See [goals and roadmap](PROJECT_GOALS_AND_ROADMAP.md) for the order of work.

## 1. Stuck wheels

**Problem:** when a wheel is blocked, the velocity loop sees no motion and keeps adding lean. When the wheel frees,
the robot is leaning too far and lurches. If only one wheel is blocked, the robot also swings around it.

**Rule: never cut the motors for a stuck wheel.** That makes the robot fall.

**Detecting it.** A wheel counts as stuck when all of these hold for 0.3 s **(start)**:

- Its current is above 2 A **(start)**. Holding still on a 1:12 ramp needs only about 1 A per wheel (estimate).
- It turns slower than 0.03 m/s **(start)**.
- The robot is asking to move: a speed command, or a lean correction that is still growing.

Judge each wheel separately, using its measured current and speed (both arrive about 50 times a second).

| Stage | What it does | Pass before moving on |
|---|---|---|
| A. Watch only | Print `STALL: L/R/BOTH` and flag it in recordings. No change to balance | Catches every blocked wheel, with no false alarms on slopes, carpet or gentle pushes |
| B. Stop the build-up | Freeze the velocity integral, and pause wheel match and heading correction, while stuck | Lean stops growing while blocked |
| C. Let go gently | On release, return to the lean from before the block at a limited rate, with speed held near zero | No lurch over 0.3 m/s **(start)** when the block is pulled away |
| D. Back off | After 1 s stuck, set speed to 0 and tell the Jetson. It backs up about 0.3 m, then retries once at a steady 0.3-0.5 m/s, or goes around | Crosses a 1/2 in beveled threshold, or gives up safely |

**Related fix for stage B:** the velocity loop limits how fast lean can change after the PID has run, so the PID does
not know its output was held back. Stop the integral growing whenever that limit or the lean limit is active.

**Test order:** simulation, then a soft block in front of both wheels, then one wheel, then a real threshold. Use a
spotter and a loose strap. Do this **before** raising the lean limit past 2.5 deg (1.5 to 2.5 was checked with held wheels in simulation, and on level floor), because more lean means a bigger lurch.

## 2. Heading without the compass

**Problem:** the firmware uses the BNO085 `ROTATION_VECTOR`, which includes the compass. Motors, steel and rebar
disturb it. In `robot_log_20261228_161245.txt` heading moved about 6 deg in 14 minutes while the wheels read zero.

**Decision (proposed): use three layers, each fixing what the one below cannot.**

| Layer | Runs on | Job |
|---|---|---|
| Gyro turn rate | Teensy | Steering. Compare the turn rate asked for with the gyro's turn rate. No compass, no wraparound |
| `GAME_ROTATION_VECTOR` | Teensy | Short-term heading hold. Same sensor fusion without the compass, so magnets cannot pull it |
| Lidar map matching | Jetson | Long-term heading. Corrects the slow drift whenever the robot is navigating |

- The trade-off is slow drift. SparkFun lists [0.5 deg per minute](https://www.sparkfun.com/products/retired/14686)
  for this mode on the closely related BNO086. Ours must be measured.
- **Standing still:** when both wheels read zero and the turn rate is near zero, hold the heading fixed so it cannot drift.
- **Cross-check:** `(right speed - left speed) / track width` should match the gyro. A mismatch means a wheel is slipping
  or stuck. This needs the track width measurement.
- Heading starts at 0 at each power-up. That is fine: heading hold only needs "where I was pointing when armed".

**Steps**

1. Compare first. Read both modes at once for 15 minutes, disarmed and still, then with the wheels raised and motors
   running. Then turn the robot exactly 360 deg and see which returns closest to its start.
2. Check that **tilt** agrees between the two modes within 0.1 deg. Tilt comes from the same reading, so this
   switch touches balance. It needs its own floor test.
3. Switch, repeat the standard comparison run, then add the turn-rate loop (section 3, stage 2).

## 3. Jetson control

**Principle:** the Teensy keeps the robot up. The Jetson only asks for a forward speed and a turn rate, and the
Teensy limits both. If the Jetson, USB or controller drops out, speed goes to zero and the robot keeps balancing.

**Already there:** the `#VEL=<m/s>,STEER=<rad/s>` command, a 250 ms firmware timeout that zeroes it, a 500 ms watchdog
in `jetson_bridge.py`, and command priorities (controller, then Nav2, web, voice).

**Problems found by reading the code (not fixed yet)**

| Problem | Effect |
|---|---|
| The firmware reads `STEER` and ignores it | The robot cannot be steered |
| Turn rate in `balance_bridge_node.py` spikes when heading crosses +/-180 deg | Navigation sees a false spin |
| Nothing publishes `/imu/data` | The position filter runs without its IMU input |
| `balance_bridge_node` and the position filter both publish `odom -> base_link` | The robot's position can jump between two answers |
| Without an ESP32 plugged in, `esp32_joy_node` picks the first `/dev/ttyACM*` | It can open the Teensy's port and disturb the link |
| When the controller goes quiet for 0.5 s, the next source takes over | Letting go of the controller could hand control to Nav2 |

**Fixed 2026-12-28, not yet tried on an ESP32:** `ps3_bridge.ino` read a centered stick as full forward and full turn. Confirm
that centered sticks read 0 before driving with it.

| Stage | Work | Pass before moving on |
|---|---|---|
| 0. Fix offline | The Jetson problems above, fixed device names, tests. Needs no robot | Tests pass; one source for each position |
| 1. Listen only | Jetson connected, wheels raised, reading data | 30 minutes with no dropouts |
| 2. Steering in firmware | Turn-rate loop from the gyro. Limits (start): 0.5 rad/s, gentle ramps on speed and turning. Total balancing current always comes first | Wheels raised, then floor: turns 90 deg each way without rolling away |
| 3. Controller driving | PS3 controller at 0.2 m/s, then 0.5 m/s. Spotter and strap | 10 minutes of driving, plus unplugging the USB and switching off the controller while moving |
| 4. Position | Measure wheel travel and track width; check a 5 m line and a 2 m square; add lidar mapping | Returns within 0.2 m of its start (start) |
| 5. Navigation | Nav2 at 0.5 m/s, stuck-wheel reports, no-go areas | 20 clean runs in a row |
| 6. Demos | The 8 demos | Each demo's own tests |

Only one computer can own the Teensy's USB port. Close the tuning GUI before starting the Jetson bridge.

### PS3 controller

**Hardware on hand:** a USB Bluetooth adapter, probably a Kinivo BTD-400 (Broadcom BCM20702; **check the label**), and an
ESP32 with a bridge sketch already written.

**Recommended: adapter in the Jetson.** It removes a board, its firmware and a USB link. Keep the ESP32 as the fallback.
To drive without the Jetson, see the [option below](#option-drive-without-the-jetson-esp32-wired-to-the-teensy).

1. Plug the adapter into the Jetson and check that `lsusb` and `bluetoothctl list` show it.
2. Connect the controller by USB cable once to pair it, then unplug it and press the PS button.
3. If it asks for a PIN, the cause is a known [Ubuntu 22.04 Bluetooth update](https://bugs.launchpad.net/bugs/2045931).
   The workaround, `ClassicBondedOnly=false` in `/etc/bluetooth/input.conf`, also lets unpaired input devices connect.
   Decide on it knowingly, and do not leave it on at shows if another controller or the ESP32 works.
4. Use the ROS `joy` node for `/joy`. Its button numbers will differ from `esp32_joy_node`, so it needs its own
   `teleop_twist_joy` settings. Turn off the turbo button until stage 5.

**Controls (proposed)**

| Input | Action |
|---|---|
| Hold R1 | Allow driving. Letting go means speed 0, still balancing |
| Left stick / right stick | Forward speed / turning |
| Circle | Stop and stay stopped until R1 is released and pressed again. Also blocks Nav2 |
| L2 + R2 + Select | `#KILL`: motors off. **The robot falls** |

**The controller is not the emergency stop.** It depends on Bluetooth, the Jetson and USB. Shows still need a separate
wireless stop that works without them, plus a kickstand or bumpers for when it trips.

### Option: drive without the Jetson (ESP32 wired to the Teensy)

**Update 2026-12-29:** now proposed as the first way to drive, from a phone. See the [wireless driving plan](WIRELESS_DRIVING_PLAN.md). The
wiring and power notes below still apply.

**Status: not built.** The Jetson route above is still the plan for navigation and demos.

**Choose this if** driving with the Jetson off, removed or crashed becomes a real need. The controller then works the same
way with or without the Jetson. The cost is one more board, new Teensy code and a separate power supply.

```
PS3 controller --Bluetooth--> ESP32 --serial wire--> Teensy --> motors
                                    Jetson --USB-------^   (optional)
```

Bluetooth stays off the Teensy, so a pairing or radio problem cannot hold up a balance step.

**Wiring (check that the pins are physically free first)**

| ESP32-WROOM | Teensy 4.1 | Purpose |
|---|---|---|
| GPIO 17 (TX2, printed TX on the SparkFun WRL-20168) | Pin 28 (RX7) | Controller data |
| GPIO 16 (RX2, printed RX) | Pin 29 (TX7) | Status back to the ESP32 (optional) |
| GND | GND | Shared reference |

- Both boards use 3.3 V signals, so no level shifter is needed. The firmware already sends a battery message once a second on `Serial7` (pins 28 and 29); driving shares that port.
- Put 1 kOhm in each signal wire, near the board that sends, for when only one board is powered.
- The three boards can share the [printed stack](../hardware/electronics_stack/README.md).
- Do not use the ESP32's USB serial pins (GPIO 1 and 3). They print startup text.
- It must be an original ESP32, such as the WROOM. The S3 and C3 lack the Bluetooth Classic that PS3 controllers use.
- Do not power the ESP32 from the Teensy's 3.3 V pin. It is limited to 250 mA and also feeds the IMU.

**Power**

The Teensy runs from USB today, so with no laptop or Jetson it needs its own 5 V.

- **To try it:** a USB power bank into the Teensy's USB port, and a second bank port for the ESP32. Nothing needs cutting, and
  the motor-controller isolation is kept. Check that the bank does not switch itself off at low load, because losing
  power means the robot falls.
- **Finished robot:** a fused 5 V converter rated for at least 60 V input. Cut the Teensy's `VUSB-VIN` pad first, so USB and
  the converter are never joined. Prefer an **isolated** converter: an ordinary one ties the Teensy's ground back to the
  battery and bypasses the isolators' ground separation.
- **Power order:** the notes warn that the motor controllers can push power into an unpowered Teensy. The ADuM1201
  isolators fitted on 2026-12-28 should prevent that. Confirm it: main battery on, Teensy off, and its 3.3 V rail should
  read near 0 V.

**What the software has to do**

| Part | Work |
|---|---|
| ESP32 | Send a short line 50 times a second with a counter, sticks, buttons and a checksum. Send only when the controller has sent new data, so a frozen controller looks like silence |
| Teensy: reading | A separate, non-blocking reader on `Serial7`. Drop any line with a bad checksum |
| Teensy: signal loss | Its own 250 ms timeout: speed and turn go to 0 and the robot keeps balancing. It cannot share the Jetson's timer, or one source could hide the loss of the other |
| Teensy: who drives | See the table below |
| Teensy: steering | The turn-rate loop from stage 2. **Needed on every route,** since `STEER` is ignored today |
| Teensy: limits | 0.2 m/s and 0.5 rad/s to start, with gentle ramps. Refuse to drive if the velocity loop is off |

**Who is driving**

| Situation | Result |
|---|---|
| R1 held | The controller drives and overrides the Jetson |
| R1 released | Speed 0. The Jetson does **not** take over by itself |
| Triangle held for 1 s, R1 released | Hands control to the Jetson, if it is connected |
| Circle | Stop, and stay stopped until R1 is released and pressed again |
| Controller signal lost, either mode | Speed 0, still balancing, until the controller is back and R1 is pressed |
| Hold L1 + Start for 1 s | Arm. All the normal arming checks still apply |
| L2 + R2 + Select | `#KILL`: motors off. **The robot falls** |

**Test order**

| Step | Test | Pass before moving on |
|---|---|---|
| 1 | ESP32 on the bench, not wired to the robot | Centered sticks read 0. Forward, back, left and right have the right sign |
| 2 | Simulation tests for the reader, timeout and who-drives rules | All pass. Motor commands are unchanged with no controller |
| 3 | Wired up, wheels raised, motors disarmed | 30 minutes with no bad lines. Balance step timing unchanged |
| 4 | Wheels raised, armed | Speed goes to 0 when the controller is switched off, walks out of range, or the wire is pulled |
| 5 | Floor, spotter and strap, laptop connected | 10 minutes at 0.2 m/s, then 0.5 m/s |
| 6 | Floor, laptop unplugged | Repeat step 5 on battery power |

**Before step 5:** the floor push test passes, and stage 2 steering works.

**Trade-offs**

- **No log without a computer.** The tuning GUI saves the logs and 500 Hz recordings, so step 5 comes before step 6.
- **Battery warnings** need the buzzer or controller rumble fitted ([section 4](#4-battery-warnings-and-display)), because the
  text warning only goes to the GUI.
- **Pairing:** a PS3 controller remembers one host, so moving it between the Jetson and the ESP32 means pairing it again.
- **Still not an emergency stop.** It needs Bluetooth, the ESP32 and the Teensy all working.

## 4. Battery warnings and display

**Buzzer and rumble: code written 2026-12-28 and tested in simulation. Not wired or run on hardware.**

| Level | Lower controller reading, for 2 s | Buzzer | Controller |
|---|---|---|---|
| OK | 35.5 V or more | Silent | Nothing |
| Low | Below 35.5 V | One short beep every 5 s | Short buzz every 10 s |
| Critical | Below 34.5 V (arming is also refused) | Rapid beeping | Strong buzz every 2 s |

Neither one ever cuts the motors. If the controllers stop reporting, the old voltage is ignored after 2 s.

| Wire | From | To |
|---|---|---|
| Buzzer signal | Teensy pin 30 | Buzzer module `S` or `I/O` |
| Buzzer power | Teensy 3.3 V and GND | Buzzer module `+` and `-` |
| Battery status | Teensy pin 29 (TX7) | ESP32 GPIO 16 |
| Ground | Teensy GND | ESP32 GND |

- Use a 3.3 V **active** buzzer module with its own transistor. A bare buzzer can draw too much for a Teensy pin.
- It chirps once at power-up. If it stays on instead, it is a "low level trigger" module: set `BUZZER_ON` to `LOW`.
- Rumble works whether the ESP32 is plugged into the Jetson or running on its own. It does not work when the controller is
  paired straight to the Jetson.
- **To test:** temporarily raise `BATTERY_WARN_V`, `BATTERY_WARN_CLEAR_V` and `BATTERY_ARM_MIN_V` above the present reading,
  with the wheels raised. Do not run the pack down to test it.
- These see only the total voltage. Fit one cell alarm to each 5S pack to catch a single weak cell.

**Display (proposed, not built):** a 2.4 in, 128x64 OLED (SSD1309) on the ESP32, fixed to the body rather than the mast. The
`BAT` line already carries voltage, level and armed state. Do not put it on the Teensy: a slow screen update could delay
balancing, and it must never share the IMU's wires.
