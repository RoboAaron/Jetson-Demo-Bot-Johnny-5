# 3D printing guide

Everything printable for Johnny-5, what it is for, and when to print it. Checked against a Prusa Core One (250 x 220 mm bed): every part fits.

**For every part:** units are mm, 100% scale, 0.2 mm layers, no supports, keep the orientation as exported.

Names are the same in GitHub and Google Drive, except where the Drive name is given.

## 1. Ready when you want them

None of these wait for a measurement. Drive folder: `CAD/Test pieces - OK to print`.

| File | What it is for | Material | Text to paste to the printer operator |
|---|---|---|---|
| [`tap_guide.stl`](robot_model/out/drill/tap_guide.stl) | Holds a tap upright: M2.5, M3, M4, M5, 1/4-20 | PETG or PLA | Print 1. 0.2 mm layers, 4 walls, no supports, 100% scale, text side up. |
| [`jetson_agx_orin.stl`](robot_model/out/coupons/jetson_agx_orin.stl) | Checks the four Jetson screw holes | PETG or PLA | Print 1. 0.2 mm layers, no supports, 100% scale, flat side down. |
| [`lidar_stl19p.stl`](robot_model/out/coupons/lidar_stl19p.stl) | Checks the three LiDAR screw holes | PETG or PLA | Same as above. |
| [`imu_bno085.stl`](robot_model/out/coupons/imu_bno085.stl) | Checks the four IMU screw holes | PETG or PLA | Same as above. |
| [`camera_oak_d_pro.stl`](robot_model/out/coupons/camera_oak_d_pro.stl) | Checks the two camera screw holes | PETG or PLA | Same as above. |

To use a test plate, hold it against the real part. Every hole should line up. If one does not, do not drill that pattern.

## 2. Parts that go on the robot

Drive folder: `CAD/Teensy stack - print these`. Details: [electronics_stack/README.md](electronics_stack/README.md).

| Order | File (Drive name) | What it is for | Text to paste |
|---|---|---|---|
| 1 | [`hole_check.stl`](electronics_stack/hole_check.stl) (`1_hole_check.stl`) | Checks the Teensy board's holes before printing the base | Print 1 in PETG. 0.2 mm layers, no supports, 100% scale, flat side down. Then wait for my OK. |
| 2 | [`base.stl`](electronics_stack/base.stl) (`2_base_v3.stl`) | New Teensy base, for M2.5 x 10 screws. **Only after the hole check fits** | Print 1 in PETG. 0.2 mm layers, 4 walls, no supports, 100% scale, flat side down. |
| Any time | [`isolator_mount.stl`](electronics_stack/isolator_mount.stl) (`3_isolator_mount_v2.stl`) | Holds the two isolators at the front edge of deck 2. Version 1 is already on the robot | Print 1 in PETG. 0.2 mm layers, 4 walls, no supports, 100% scale, flat on its back as exported. |

The upper deck is already printed and fits, so it does not need a reprint. [`upper_deck.stl`](electronics_stack/upper_deck.stl) (`optional_upper_deck_v3.stl`) only has closer screw holes and easier zip tie slots.

## 3. Drill guides: wait, these are drafts

Drive folder: `CAD/Drafts - do not print or drill`. Files: `DRAFT_lower_guide.stl`, `DRAFT_middle_guide.stl`, `DRAFT_upper_guide.stl`, for decks 1, 2 and 3.

**Do not print them yet.** Ten parts are still to be measured, so those holes are missing. The list is in [ASSEMBLY.md](robot_model/ASSEMBLY.md). When every hole on a deck is confirmed, its file is named `FINAL` instead of `DRAFT`.

**Until then, use paper:** print [`drill_sheets.pdf`](robot_model/out/drill/drill_sheets.pdf) (Drive: `DRAFT drill sheets - print on paper at 100%.pdf`) on Letter paper at "Actual size". The 50 mm line must measure 50 mm. Lay the real parts on it and write your measurements on the sheet.

**When a guide says FINAL,** paste this:

> Print 1 in PLA. 0.2 mm layers, 4 walls, 20% infill, no supports, 100% scale. Keep the orientation as exported, flat side down with the raised edges up. Center it on the bed, and keep any skirt or brim under 5 mm wide.

- Each is 206.2 x 206.2 x 8.5 mm. That leaves about 7 mm on each side of the bed in the 220 mm direction.
- PLA, because it is stiff and usually prints close to size. Open the door or top vent, because the printer is enclosed.

**Using a guide**

1. Measure it first. From the inside face of each raised edge to the opposite side must be 203.2 mm, within about 0.3 mm.
2. Turn it over, so the raised edges hook over the deck's **front** and **left** edges. The writing now reads the right way round, with "FRONT UP" toward the front of the robot.
3. Clamp it down. Start every hole with a 5/64 in (2.0 mm) bit.
4. Take the guide off. Open each hole to the size on the drill sheet.
5. Try all of this on scrap first. Wear eye protection, and clamp the metal.
6. Put `tap_guide.stl` over each hole marked "Tap" and turn the tap by hand, with cutting fluid.

## Old files, do not print

The older Drive folder `Johnny-5 electronics stack` has a first version of `base.stl` that does not fit.
