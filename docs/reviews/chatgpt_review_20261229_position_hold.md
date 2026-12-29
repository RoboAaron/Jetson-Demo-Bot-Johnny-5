# ChatGPT review of position hold (2026-12-29), checked

ChatGPT's answer to [the review prompt](external_review_prompt_20261229.md), condensed, with its main new claims checked
against the code and recordings. It did not see [Gemini's review](gemini_review_20261229_position_hold.md).

**ChatGPT's verdict:** the cascade is sound and Set C is the best setup so far. Keep it and stay at 3 A. Fix the safety gaps,
then measure the robot before testing slopes or raising the current.

| Claim | Check | Result |
|---|---|---|
| The tilt filter can be turned down to 0 while armed, which freezes the angle the controller uses | Confirmed: `a` allows 0, and loading saved settings accepts 0 | **Real. Needs several key presses, but must be blocked** |
| Gains and the wobble filter can be changed while armed | Confirmed | **Real. Block the gains and filters while armed** |
| Position hold misses a frozen or restarted wheel counter | Confirmed: a jump over 100 steps is dropped without a warning, and a count that stops changing is never compared with speed | **Real. Never seen in a log** |
| If position hold drops out while moving, the backup loop starts without the learned lean | Confirmed | **Real. Carry the lean over** |
| Steering correction can take current away from balancing | Confirmed in the code. In 4 recordings the steering part peaked at 0.57 A and no wheel reached 3 A | **Real, not happening yet. Fix before steering or harder pushes** |
| Stop the learned lean building while the robot is stuck | In simulation: 0-0.1 m less roll after a push, no clear gain in stopping distance. A stuck robot would also stay stuck | **Leave it for now. Record it, then decide with measured friction** |
| A motor command can be missed between two steps | Confirmed, but the next step replaces it about 2 ms later | **Minor** |
| Set A already had a weak pull back to its spot through Vel Ki | Correct: about 0.6 deg/m. "Position feedback was missing" was too strong | **Correction accepted** |
| The true stability margin is unknown | Fair. Set A is 1.9 dB below Set B in damping gain, but that is not a measured margin | **Agree. Gemini's and our figures are estimates** |
| Do not add a 50 Hz notch from this data | The cause of the 50 Hz shaking is not proven | **Agree** |
| Wireless stop and fall protection come too late in the plan | The plan had them after driving | **Agree. Moved ahead of more current** |

Its datasheet figures were not checked.

## Where the two reviews agree

- Keep the cascade and the Set C gains. Stay at 3 A.
- Set B was too close for comfort, and the simulation cannot judge the 50 Hz shaking.
- Fix the position hold checks and block gain changes while armed.
- The learned lean stored while stuck probably made pushes 1 and 3 roll farther.
- Measure the robot before raising the current.

## Where they differ

| Topic | Gemini | ChatGPT | Decision |
|---|---|---|---|
| 50 Hz margin | Speed up motor commands, add a gyro low-pass | Do not tune, measure first | Do both filter and timing changes, one at a time, with gains fixed. They reduce shaking gain without a new balance tune |
| Stuck wheels | Change ramp and slew limits | Stop the trim building | Neither yet. Neither showed a clear benefit |
| Slope test | After the patch | After measuring | After the patch and the basic measurements, which take about 20 minutes |
