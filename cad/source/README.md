# How the v9 files are made and checked

Python 3.12 with `build123d`, `trimesh`, `python-fcl`, `shapely`, `scipy`, `rtree` and `networkx`. Run from the repository folder. Use new folders outside the repository for the output.

## Make the files

```
python cad/source/build_robot.py cad out/unbranded
python cad/source/close_meshes.py out/unbranded/print
python cad/source/brand_robot.py out/unbranded out/branded
```

`build_robot.py` reads the archived v8 files and `head_motion_mount.step`. `brand_robot.py` adds the FRTR.lab mark and writes the three STEP files and the six marked STL files; the other 32 STL files are the ones in `out/unbranded/print`. `wordmark.py` draws the letters.

A new run gives the same shapes as the published files, within 0.02 mm. The files are not identical byte for byte, and a few symmetric parts can come out lying on their other flat side.

## Check the files

| Command | What it checks |
| --- | --- |
| `python cad/source/audit_robot.py holes cad` | Rail, screw, clamp and PCB holes: open and the right size |
| `... audit_robot.py clash_body cad`, `clash_leg` | Parts that overlap. Known overlaps are listed with the reason |
| `... audit_robot.py swing cad` | Room around both batteries, the holders and the switch with the hips from -35° to +35°. `swing_back` and `swing_front` do one end |
| `python cad/source/swing_parts.py <robot.step> <folder>`, then `battery_bay_check.py <folder> <rear: back, or front> <holder shift> <pack centre>` | The same with every thigh and knee position covered, for any pack size |
| `... audit_robot.py prints cad` | Every STL is closed and stands on the print bed |
| `python cad/source/check_prints.py match cad` | Every STL is the same shape as its part in the STEP file, and not mirrored |
| `... check_prints.py letters cad` | The lettering reads the right way round |
| `python cad/source/check_branding.py solids out/unbranded cad` | Only the marked faces differ from the unbranded files. Also `marks` and `clear` |
| `python cad/source/negative_controls.py cad out/faults` | Puts 10 known faults in a copy and expects every check to report them. The folder must be new |

These are geometry checks. They do not replace a test print, a test fit or a load test.
