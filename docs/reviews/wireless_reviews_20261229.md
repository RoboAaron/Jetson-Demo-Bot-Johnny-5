# Wireless plan: what Gemini and ChatGPT said, checked

_2026-12-29. Both answered the [review prompt](external_review_prompt_20261229_wireless.md) without the 25 Hz floor result, which was still blank.
Checked against the code and the [measured-robot simulation](../../tests/firmware/measured_robot/robot_sim.cpp)._

| | Gemini | ChatGPT |
|---|---|---|
| Bench work (steps 1-3) | GO WITH CHANGES | GO WITH CHANGES |
| Floor driving (step 6) | GO WITH CHANGES | **NO-GO as written** |

## Points checked

| Point | Raised by | Finding |
|---|---|---|
| The target spot runs ahead while the wheels are blocked, then the robot lurches after release | Both | **Real.** Simulated at 0.2 m/s with the old plan: median 0.31 m on flat, 0.85 m down 1 deg. Gemini's 2.44 m was not reproduced |
| A 0.3 m stop from 0.2 m/s is not possible | Both | **Real.** Simulated 1.00 m with the old plan's ramp, 0.50 m with the stop chosen below |
| Repeated ESP32 lines can hide a frozen phone | Both | **Real.** The plan had the ESP32 sending 50 lines a second from a phone that updates 20 times a second |
| Browser can miss a finger release; Wi-Fi can deliver old messages late | Both | Accepted. Test on the real phone |
| USB keys `6` and `V` change speed while armed, with no timeout | Both | **Real, in today's firmware** |
| Gyro turn rate has the opposite sign to heading, because the sensor is upside down | Gemini | **Correct by the math.** Confirm by hand, disarmed, before using it |
| `Serial7` has only the default receive buffer | Gemini | **Real.** `Serial1` and `Serial2` have extra, it does not |
| Simulation cannot test turning | ChatGPT | **Real.** It averages both wheels |
| Shaking just after a push was left out of the 25 Hz check | ChatGPT | Fair. Checked: the worst 0.2 s in the four 25 Hz recordings is 0.68 deg/s, pushes included. Passes |
| CONTROL_PLANS says pins 28 and 29 are unused | ChatGPT | **Real.** The battery message uses them. Corrected |
| Raise overspeed confirmation from 40 to 160 ms | Gemini | Not changed. No log shows a slipping wheel tripping it |

## Where they disagree

| Question | Gemini | ChatGPT | Plan |
|---|---|---|---|
| Lean limit before driving | Raise to 2.5 deg | Keep 1.5 deg | Keep 1.5 deg and drive on flat floor only. Simulated down 2 deg, some robots ran away over 11 m at 1.5 deg and none did at 2.5 deg |
| First speed | 0.2 m/s | 0.1 m/s | 0.1 m/s |
| Compass-free heading before turning | Yes | Compare first | Compare first, then decide |
| Something that catches the robot, and a separate stop, before floor driving | Not needed at 0.2 m/s, with a spotter | Required | **The user decides before step 6** |

## How to stop when the button is released

24 simulated robots, median roll after release at 0.2 m/s (worst in brackets):

| Method | Flat | Down 1 deg | Blocked, then freed, down 1 deg |
|---|---|---|---|
| Old plan: slow the command at 0.08 m/s2 | 1.00 m (1.13) | 0.98 m (1.05) | 0.85 m (1.05) |
| Gemini: command 0, spot follows the robot until it stops | 0.70 m (1.65) | 2.06 m (2.89) | 0.02 m (0.31) |
| **Chosen: command 0, spot set once where the button was released** | **0.50 m (0.56)** | **0.58 m (0.67)** | **0.02 m (0.31)** |

From 0.1 m/s the chosen method rolls 0.21 m on flat. It then comes back toward that spot. Distances are only as good as the
simulation, which has not been checked against the robot for position.
