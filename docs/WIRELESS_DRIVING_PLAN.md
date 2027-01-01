# Plan: wireless driving, phone first

_Proposed 2026-12-29, revised the same day after [both reviews](reviews/wireless_reviews_20261229.md). Step 1 (phone page and ESP32 sketch) is written, tested on the computer and compiled for the SparkFun board, not yet flashed. The Teensy part (step 2) was written and simulated on 2026-12-31, not yet flashed._

**Goal:** drive and steer Johnny-5 from a phone, without the Jetson, while the Teensy keeps it balanced. The PS3 controller later
replaces only the phone part.

## Gate: what must be true before driving code starts

1. **The 25 Hz floor test passes** (criteria below). **Met 2026-12-31** with the settling fix ([results](STATUS_AND_GAME_PLAN.md)).
2. **Gemini and ChatGPT both answer GO or GO WITH CHANGES** to the [review prompt](reviews/external_review_prompt_20261229_wireless.md). **Met for bench steps 1-3.** For floor driving ChatGPT said NO-GO as written; its points are in this version, except the one the user decides before step 6.
3. **No open blocker.** Every blocker they raise is checked against the code and recordings. Real ones go into this plan first.
   If they disagree on something that matters, the user decides after seeing both sides.

Agreement is not proof. They catch mistakes in the plan, and the bench and floor steps test the robot.

### 25 Hz floor test

Set C, 0.80 deg, 3.0 A, flat floor, five gentle pushes, hands off.

| Check | Pass |
|---|---|
| Fast shaking (42-60 Hz gyro, 500 Hz recording) | Under 1 deg/s RMS, including right after a push |
| Faults | No cutoffs, no new sensor or motor-link errors |
| Hands | No catches |
| Resting distance from the tape mark | Measured by hand after each push. 0.35 m or less now; the goal is 0.15 m |

**Result, 2026-12-29 21:20:** shaking and faults passed. Position did not, and the run was not clean, so **the gate is not passed yet**. It breaks
loose from friction by itself and rolls past its spot. A fix is built and simulated but not floor tested ([details](STATUS_AND_GAME_PLAN.md)). Repeat this test with it.

**Repeat, 2026-12-31: passed.** Ten pushes, all within 0.15 m of the tape. One was held by hand.

Position accuracy is improved with calculated gains after this test. Bench steps 1-3 below can go ahead at 0.35 m. **Floor driving
(step 6) waits for the rock-solid goal:** ten gentle pushes in a row, hands off, each resting within 0.15 m.

## Design

```
Phone web page --Wi-Fi--> ESP32 --serial wire--> Teensy --> motors
```

| Part | Proposal |
|---|---|
| Phone to ESP32 | The ESP32 makes its own password-protected Wi-Fi network and serves the page. The page sends its state 20 times a second over a WebSocket, with a counter that goes up only while a finger is really on the button. Lifting, sliding off, a call, a locked screen or a hidden page all count as release. One driver at a time |
| Why not Bluetooth | A page needs no app and works on iPhone and Android. iPhones do not allow Bluetooth serial or Bluetooth web pages in Safari |
| ESP32 to Teensy | `Serial7`, 115200 baud, checksum on every line. The ESP32 passes on each phone message once, with the phone's own counter, and **never repeats an old one**. Wi-Fi power saving off. The Teensy needs a bigger receive buffer on this port and a fixed limit on bytes read per loop. [Wiring and power](CONTROL_PLANS.md#option-drive-without-the-jetson-esp32-wired-to-the-teensy) |
| Lost signal | If the phone's counter has not moved for 250 ms, the Teensy treats it as a release and keeps balancing. Driving again needs a release, then a fresh press. The same applies after arming or any restart |
| Hold to drive | Speed and turn count only while a button on the page is held |
| Motor off | Sends `#KILL`. **The robot falls.** Not an emergency stop, because it needs the phone, Wi-Fi and ESP32 |
| Arming from the phone | Not in the first version. Arm from the GUI |

### Changes in the Teensy

- **Speed:** position hold already accepts a commanded speed by moving its target spot. Add a ramp for speeding up, because a new command jumps today.
- **Stopping:** on release the command goes straight to 0 and the target spot is set once, to where the robot was at that moment. The existing
  lean-rate limit keeps it smooth. In simulation this rolls about half as far as slowing the command gradually
  ([comparison](reviews/wireless_reviews_20261229.md#how-to-stop-when-the-button-is-released)).
- **Blocked wheels:** while driving, the target may get only a short way ahead (start with 0.10 m), not the 1.5 m allowed when standing.
- **Reversing:** stop first, then drive the other way.
- **Turning:** move the heading target at the commanded turn rate and keep the heading hold (Kp 0.05). Add gyro turn-rate damping
  (the gyro's sign is opposite to heading because the sensor is upside down: check by hand, disarmed), since heading swings 10-23 deg after a push now. Balance keeps first call on motor current, as today.
- **Compass:** heading uses it today. Decide whether to switch to the compass-free reading first ([plan](CONTROL_PLANS.md#2-heading-without-the-compass)).
- **Who drives:** the phone and the USB `#VEL` command never mix. Releasing the button does not hand control to the other.
  The USB keys `6` and `V`, which change speed today with no timeout, are blocked while armed.

### Starting limits

| Limit | Start | Why |
|---|---|---|
| Speed | 0.1 m/s, then 0.2 m/s | Chosen when the lean limit was 1.5 deg, about 0.12 m/s2 of braking (calculated). Set C now allows 2.5 deg |
| Speeding up | 0.08 m/s2 | Uses about 1 deg of the 2.5 deg lean limit |
| Floor | Flat only | A 1 deg slope uses up to about 1 deg of lean. Down 2 deg, some simulated robots ran away |
| Turn rate | 0.5 rad/s | Slow enough to watch |

**0.5 m/s has to wait for more lean** (written for the 1.5 deg limit, not yet redone for 2.5 deg): at 1.5 deg it needs over 1 m to stop, and the goal is 0.5 m. Raising the lean limit is a separate,
tested step.

## Step 1: bench test on a real phone (2026-12-31)

ESP32 on USB, nothing wired to the robot. From the pasted Serial Monitor lines and the user's report:

- Forward, back, left and right send the right signs, go to 0 on release, and no message was skipped.
- `# phone quiet` appears when the phone is lost. It comes back as a new session sending only 0.
- Reconnecting was choppy: two more gaps over 250 ms before it settled. All zeros, so harmless there.
- Holding the red button sends `KILL` three times.
- **The 30 s hold failed.** Forward was cut off after 8 s, and after 26 s on the second try. Messages stall for about 0.2 to 0.35 s
  on a 30 s rhythm (for example 14:20:37, 14:21:07, 14:21:37, 14:22:07). Over 250 ms counts as a lost phone, so the ESP32 then ignored
  the held button until it was released, as designed. The page still showed the button as pressed.
- Nothing in the sketch runs every 30 s, and the rhythm does not line up with ESP32 start-up. A Wi-Fi scan by the phone is the likely
  cause, not proven.
- **One unexplained ESP32 restart** at 14:23:22 (`POWERON_RESET`). The user did not reset or unplug it, and the laptop's USB log shows no
  disconnect. That code means the reset line or board power, not a crash in the sketch. A restart starts a new session, so the Teensy stops.
- **Still open:** what to do about the stalls, whether the restart happens again, and the usual Delay reading.

On Ubuntu the port vanished until `brltty` was removed, because that program claims the board's CH340 USB chip.

## Step 2: the Teensy part (2026-12-31, simulated)

Code: `drive_link.h`, `servicePhoneDrive()` and `pos_hold_step()`. Simulation: `python3 tests/firmware/measured_robot/drive.py`.

- With no phone connected, the motor commands in simulation are byte-for-byte the same as the build that passed the ten-push test.
- Driving needs Gain Set C, and the arming ramp finished. A button already held when it connects or arms does nothing.
- **Starting off:** the wheels need about 1 deg of lean to break loose, so it leans harder for about a second until they do. Without that the simulated robot never got going.
- Whoever drives first after arming, phone or USB, keeps control until the motors stop.
- **Red button on the phone now works: the motors stop and the robot falls.**
- The heading target stays within 18 deg of the real heading. Turning has only been checked for direction, not simulated.
- `WHEELS:` now logs `phone`, `drive`, `turn`, `badLines` and `gyroZ`. `gyroZ` is for checking the gyro's turn sign by hand. Turn-rate damping is **not** built yet.

| 32 simulated robots, none fell | Typical speed | Rolls on after letting go, typical / worst |
|---|---|---|
| 0.1 m/s forward | 0.11 m/s | 0.13 / 0.26 m |
| 0.1 m/s backward | 0.12 m/s | 0.17 / 0.28 m |
| 0.2 m/s forward | 0.18 m/s | 0.32 / 0.49 m |
| Signal lost at 0.1 m/s | 0.11 m/s | 0.15 / 0.29 m |
| Blocked, let go, then freed | 0 | 0.00 / 0.00 m |
| Up 1 deg | mostly **does not move** | |
| Down 1 deg | 0.17 m/s | 0.41 / 0.61 m |

**Level floor only for now.** For the wheels-raised check, press `3` first and then lower Max Current to about 1 A, because `3` sets 4 A.

## Order of work

| Step | Work | Pass before moving on |
|---|---|---|
| 1 | Phone page and ESP32 on the bench, not wired to the robot | Right signs, 0 when released. Goes quiet within 0.5 s when the phone locks, the page closes or Wi-Fi drops |
| 2 | Teensy code with simulation tests | Motor commands identical to today with no controller attached. Timeout, checksum, ramp and who-drives tests pass. The [measured-robot simulation](../tests/firmware/measured_robot/check.py) stays upright while starting, stopping, losing signal and being blocked. It cannot test turning |
| 3 | Wired up, disarmed | 30 minutes with no bad lines and unchanged balance timing |
| 4 | Wheels raised, armed | Correct direction for forward and turning. Stops on every kind of signal loss |
| 5 | Floor, standing still, controller connected but not driving | As steady as without it |
| 5b | Blocked wheels: a 2x4 in front of both tires, hold forward 5 s, let go, wait 0.5 s, pull the board away | Rolls 0.2 m or less, no catches |
| 6 | Floor driving at 0.1 m/s, then 0.2 m/s. Spotter, laptop logging | 10 minutes with no catches. Rolls 0.35 m or less after release at 0.1 m/s, 0.65 m at 0.2 m/s. Turns 90 deg each way |
| 7 | More lean, then 0.5 m/s. PS3 controller | Same tests again |

## Step 1: phone page on the bench

Code: [`esp32/phone_drive`](../esp32/phone_drive/phone_drive.ino). Needs the SparkFun Thing Plus ESP32 WROOM (USB-C, WRL-20168) and a USB cable. **Do not wire it to the robot.**

1. Flash `phone_drive.ino` (board "SparkFun ESP32 Thing Plus C") and open the Serial Monitor at 115200. It prints the Wi-Fi name, password and address.
2. Join that Wi-Fi on the phone. Stay connected if it warns there is no internet. Open `http://192.168.4.1`.
3. Hold each button and read the `DRV,session,count,speed,turn` lines.

| Do this | Expect |
|---|---|
| Hold Forward / Back | Speed 100 / -100 |
| Hold Turn left / Turn right | Turn 500 / -500 |
| Let go, or slide off the button | 0,0 at once. Sliding back on does nothing until pressed again |
| While holding: lock the phone, switch apps, close the page, turn off Wi-Fi | `# phone quiet` within 0.5 s, no more lines |
| Open the page on a second phone | "Someone else is driving" |
| Tap, then hold the red button | Tap: nothing. Hold: three `KILL` lines |

Try it on an iPhone and an Android phone if you can. The computer tests use Chrome with simulated fingers.

**For step 2, the Teensy must** check the checksum, treat 250 ms without a new count or release as a release, then want a release and a fresh
press, and refuse a count that goes backwards within a session.

## Later: PS3 or Xbox controller

[Bluepad32](https://retro.moe/bluepad32/) gives the same stick, button and rumble calls for both, so one ESP32 sketch can serve either. Only pairing differs.
The Teensy side does not change: the sketch sends the same `DRV` lines.

| | PS3 | Xbox |
|---|---|---|
| Works with this ESP32 | Yes | Models 1708 and 1797, and 1914 with controller firmware 5.15 or newer ([list](https://retro.moe/bluepad32/supported_gamepads/)). The earlier Xbox One controllers have no Bluetooth |
| Pairing | Once over USB from a computer, with a small tool ([steps](https://retro.moe/bluepad32/pair_ds3/)) | Hold its pair button |

- Keep an original ESP32 (the WROOM on hand). PS3 controllers need Bluetooth Classic, which the S3 and C3 do not have.
- It needs its own Arduino board package. The present `ps3_bridge` sketch uses a PS3-only library and would be replaced.
- Not checked: running the phone's Wi-Fi and a controller at the same time. Plan on one or the other per flash.
