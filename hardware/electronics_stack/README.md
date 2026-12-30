# Electronics stack: Teensy, isolators, ESP32

![Assembled and exploded views](assembly.png)

**First version, not printed yet.** It bolts over the end tabs of the existing Teensy breakout mount, so the Teensy stays wired.
About 116 x 41 mm, 91 mm tall. The end frames reach 11 mm past each end of the old mount.

| Level | Board | Held by |
|---|---|---|
| Bottom | Teensy 4.1 on its breakout | Existing mount |
| Middle | Two ADuM1201 boards, 21 x 10 mm | Rails and one small zip tie each. The plugs stay clear at both ends |
| Top | SparkFun WRL-20168 ESP32, 22.9 x 59.7 mm | Two screws at the USB end, two lips at the antenna end |

**Check first**

1. Teensy wires connect below it, at the breakout's terminals, so only the Teensy and its USB plug need to fit under the 45 mm deck (about 30 mm, estimated).
   Wires should leave along the long sides. The end frames leave only about 4 mm under the board at the short ends.
2. The spot needs 116 mm of length and 91 mm of height, plus room for cables.
3. ESP32 header pins must point up, or be left off. If they point down, raise `esp_lift` to about 14.

**Print** in PETG, 0.2 mm layers, 4 walls, no supports: `end_frame` twice (lying on its outer face, as exported), `isolator_deck`, `esp32_deck`.
Print one `end_frame` first and check it on the old mount.

**Hardware:** 4 M3 x 40 screws and nuts, 2 M2.5 x 16 screws and nuts, 4 M3 screws about 7 mm longer than the ones holding the mount now,
2 zip ties up to 2.5 mm wide.

**Assemble:** power off and batteries unplugged. Bolt the frames over the old tabs. Slide M3 nuts into the slots at the tops of the frames.
Fit the isolators with **every Teensy-side plug on the same long edge** and the motor-controller plugs on the other, and keep the two sets of wires apart.
Fit the ESP32 antenna end under the lips first, then screw the USB end. Put the long screws in last, from the top.

Sizes are at the top of `electronics_stack.py`. Rebuild with `python3 electronics_stack.py .` (needs `cadquery`).
