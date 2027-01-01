# Johnny-5 robot model

![Overview](out/overview.png)

A 3D model of the planned metal and Lexan robot. Every part is separate and named. **Most positions are still guesses**: see
[PARTS.md](PARTS.md) for what is trusted and what to measure.

| File | Use |
|---|---|
| `robot.yaml` | **The one file to edit.** Sizes, positions, holes, and where each number came from |
| `build.py` | Builds everything below from it |
| `as_built.yaml`, `as_built.py` | The same for **the wood robot as it stands today**, read from photos. Makes `AS_BUILT.md`, `out/as_built.glb` and two pictures |
| `WIRES.md` | Every wire with its cut length and route, and the cable holes, made by the script |
| `out/johnny5.glb` | The whole robot, for any 3D viewer |
| `out/coupons/` | Thin test pieces. Print one and check that it lines up with the real part's screw holes |
| `PARTS.md` | Parts list, measuring list and layout checks, made by the script |
| `vendor/` | Models from the makers and others, with licenses |

```bash
pip install cadquery trimesh pyyaml matplotlib fast_simplification scipy rtree shapely networkx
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

To move a deck, change its `top`. Parts and wires are placed from the decks, so they move with it.

1. Change the number in `robot.yaml` and set its status to `measured`.
2. When a part's hole pattern is known, add it under `holes` and delete it from `missing`.
3. Run `build.py`. It must say `overlaps: none` and `wires: all fit`.
4. Commit and push, then replace the copies in the Google Drive folder `Johnny 5/CAD`. The repo is the master copy.

The printed Teensy stack is read straight from [`../electronics_stack`](../electronics_stack/README.md), so there is only one copy of it.

## Layout

Where each part goes, why, and what is still undecided: [LAYOUT.md](LAYOUT.md). `layout_check.py` checks LiDAR view, balance, stiffness, falling and
carry-on size. `wires.py` draws and checks the wires.

## Better shapes for the plain boxes

- **Jetson:** a simple shape here. NVIDIA's model of the AGX Orin developer kit (`P3730_DevKit_3D_CAD_STEP_Model.7z`) needs a login, so it and everything made from it stay out of this public repo.
  To build with the real one: unpack it, run `python3 import_jetson.py <file>.stp`, then `python3 build.py private`. Results go to `out/private/`, which git ignores.
- **Motor controller:** no model with confirmed screw holes was found. Measure the board.
