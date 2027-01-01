# Gemini review of position hold (2026-12-29), checked

Gemini's answer to [the review prompt](external_review_prompt_20261229.md), condensed, with each main claim checked against
the code and recordings. No firmware has been changed because of it yet.

**Gemini's verdict:** sound structure, but do not lock the gains or test slopes yet. Kd 0.120 is too close to the 50 Hz shaking.

| Claim | Check | Result |
|---|---|---|
| Set A/C is only 1-2 dB below the 50 Hz shaking | Set B's bursts are at 49-51 Hz in both recordings. A simple loop model gives about 0-1 dB for Kd 0.120 | **Agree it is thin.** The exact number is a rough estimate. Set A/C never burst in 4 recordings (worst 1.7 deg/s, against 26 in Set B) |
| Sending motor commands at 500 Hz and a 40 Hz gyro low-pass fix it | Same loop model: +1.3 dB for 500 Hz alone, +2.5 dB for both. The low-pass did not change slow balancing in simulation | **Worth doing, but it will not reach the 6 dB Gemini asks for** |
| Position hold can switch itself off again right after being re-enabled | `wheel_odometer_update()` keeps returning false until the wheel rolls correctly above 0.15 m/s | **Real bug.** Not permanent, not silent (it prints a warning), and never seen in a log |
| `rearmYawPID()` does not reset the PID, and `#ARM` does not call it | Confirmed in the code | **Real, but no effect** while Yaw Ki and Kd are 0 |
| Angle gains can be changed while armed, and `P` adds 0.5 in coarse mode | Confirmed: one press goes from Kp 1.5 to 2.0, Set B's value | **Real. Block while armed** |
| VESC measured current is not signed by direction | Commands of -0.7 to -0.8 A read as +0.6 to +0.7 A in 3 recordings | **Real.** Affects model fitting and the stuck-wheel plan. Balancing does not use it |
| The printed tilt filter cutoff is wrong | It uses the 2 ms step, but the filter runs every 5 ms: about 9 Hz, not 23 | **Real, display only** |
| Raise the lean slew limit from 0.15 to 0.35 deg per step | The limit was reached for about 0.6 s after push 3. In simulation 0.35 did not reduce the distance rolled | **No benefit shown. Leave it** |
| The arming ramp causes the 0.36 m creep after arming | It had moved about 1 cm when the 0.75 s ramp ended. The rest took 5 more seconds | **Does not fit the log** |
| Allow 8 overspeed readings (160 ms) instead of 2 | A lifted wheel does cut both motors. But raised wheels already reach about 2.9 m/s even with 2 readings | **Real trade-off. Decide before bumps or a higher current limit** |
| A 1:12 ramp needs under 1 deg of lean trim, not about 4 | The physics is reasonable. The hand-held test on 2026-12-28 showed about 0.8 deg on a floor of about 1 deg, which is much more | **Unresolved.** The uphill and downhill test will show which is right |

**Also useful:** switch to compass-free heading with gyro damping before driving (already planned), keep the USB cable slack
at axle height, and weigh the camera and lidar before fitting them.

## Proposed order

1. One small patch: 500 Hz motor commands, 40 Hz gyro low-pass, the position hold and yaw reset fixes, and no angle-gain
   changes while armed. Gains stay locked.
2. One flat-floor run to confirm the patch, then the uphill and downhill test.
3. The measurements, including motor flux linkage.
