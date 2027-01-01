# Johnny-5 robot model

![Overview](out/overview.png)

A 3D model of the planned metal and Lexan robot. Every part is separate and named. **Most positions are still guesses**: see
[PARTS.md](PARTS.md) for what is trusted and what to measure.

| File | Use |
|---|---|
| `robot.yaml` | **The one file to edit.** Sizes, positions, holes, and where each number came from |
| `build.py` | Builds everything below from it |
| `as_built.yaml`, `as_built.py` | The same for **the wood robot as it stands today**, read from photos. Makes `AS_BUILT.md`, `out/as_built.glb` and two pictures |
| `decks.yaml`, `drill.py` | **Drilling and assembly.** Every hole in the three metal decks and the order the robot goes together. Makes [ASSEMBLY.md](ASSEMBLY.md) and `out/drill/` |
| [`../PRINTING.md`](../PRINTING.md) | Every printable file, when to print it, and text to paste to the printer operator |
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
python3 drill.py             # ASSEMBLY.md, full-size drill sheets, drill guides, tap guide and deck outlines
```

## Drilling

- `decks.yaml` copies the layout of the wood robot, which is known to fit. `robot.yaml` is the earlier plan, with a 4 in lower gap and the Jetson in the middle.
- `out/drill/drill_sheets.pdf` prints at full size on Letter paper. Print at 100% and check the 50 mm line.
- The drill guides are 205 x 205 mm and hook over the front and left edges. They print with the hooks up, then turn over to use. Every guide hole takes a 5/64 in bit, because a bigger one would already be too large for an M2.5 or M3 tap.
- Sheets and guides say `DRAFT - DO NOT DRILL` until every hole on that deck is confirmed. [ASSEMBLY.md](ASSEMBLY.md) lists what to measure.
- To add a measured part, move its line in `decks.yaml` from `unknown` to `holes`. `drill.py` then checks the metal left around each hole, and that no screw is covered by a part fitted earlier.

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
