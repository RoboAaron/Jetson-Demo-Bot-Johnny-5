# Johnny-5 robot model

![Overview](out/overview.png)

A 3D model of the planned metal and Lexan robot. Every part is separate and named. **Most positions are still guesses**: see
[PARTS.md](PARTS.md) for what is trusted and what to measure.

| File | Use |
|---|---|
| `robot.yaml` | **The one file to edit.** Sizes, positions, holes, and where each number came from |
| `build.py` | Builds everything below from it |
| `out/johnny5.glb` | The whole robot, for any 3D viewer |
| `out/coupons/` | Thin test pieces. Print one and check that it lines up with the real part's screw holes |
| `PARTS.md` | Parts list and measuring list, made by the script |
| `vendor/` | Models from the makers and others, with licenses |

```bash
pip install cadquery trimesh pyyaml matplotlib fast_simplification
```

```bash
python3 build.py             # model, picture, parts list, and a check that no parts overlap
```

```bash
python3 build.py step        # also out/johnny5.step for Onshape, Fusion or FreeCAD (32 MB, not kept in git)
```

```bash
python3 build.py templates   # drill templates (STL) and plate outlines (DXF), in out/templates
```

## Drill templates

- One per plate, 206 x 206 mm. Two lips lock against the plate's front and left edges. Guide holes are 3.2 mm, for a 1/8 in bit.
- Print with the lips up, in PETG or PLA, at 100% scale. Turn it over to use it. Check the printed plate area is 203.2 mm before drilling.
- **Each is marked `DRAFT - DO NOT DRILL` until every hole on that plate is confirmed** and its material is decided. The script prints what is missing.
- Drill pilot holes in scrap first, then lay the real parts on it.

## Updating it

1. Change the number in `robot.yaml` and set its status to `measured`.
2. When a part's hole pattern is known, add it under `holes` and delete it from `missing`.
3. Run `build.py`. It must say `overlaps: none`.

The printed Teensy stack is read straight from [`../electronics_stack`](../electronics_stack/README.md), so there is only one copy of it.

## Open questions

- **LiDAR height.** The plan says 6-8 in above the floor, but also on top of the upper deck, which is about 12.8 in up. Both cannot be true.
- **Upper and middle plate material.** The notes allow 6 mm Lexan or 3 mm aluminum on top, and do not settle the middle.
- **Bumpers and carry-on size.** The plates are 8 in deep. An inch of foam front and back makes 10 in, over the usual 9 in limit, so they should come off.

A better Jetson shape: NVIDIA publishes a STEP file for the AGX Orin developer kit (P3730), which needs a browser download.
