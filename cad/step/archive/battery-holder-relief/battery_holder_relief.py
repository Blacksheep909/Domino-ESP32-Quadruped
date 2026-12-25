"""Alternate battery holder with room for the drive servo at full hip swing.
python battery_holder_relief.py <cad folder>    (build123d)
Takes the holder out of the robot STEP and removes the outer half of the first 6 mm of each rail clip, on the side
towards the battery. Everything else, and its place on the rails, is unchanged. Same at both ends, so it cannot be
fitted the wrong way round. battery_holder.stl stays the standard part."""
import sys
from build123d import *
CAD = sys.argv[1]
RELIEF, CUT_Y = 6.0, 0.0       # length along the rail; distance of the cut from the rail centre line


def holder():
    stack = [import_step(CAD + "/step/latest/Domino_v9_full_robot.step")]
    while stack:
        c = stack.pop(); stack += c.children
        if c.label == "battery_holder" and c.bounding_box().min.X < 0: return c.solids()[0]


h = holder(); b = h.bounding_box(); n = h
rails = (34.09, 90.66)          # rail centre lines
clip = 10.0
for x in (b.min.X + clip - RELIEF, b.max.X - clip):
    for y, s in zip(rails, (-1, 1)):
        n -= Pos(x + RELIEF / 2, y + s * (CUT_Y + 5), 2.5) * Box(RELIEF, 10, 20)
assert len(n.solids()) == 1 and n.is_valid
n = n.solids()[0]; n.label = "battery_holder_relief"
print("volume %.0f -> %.0f mm3" % (h.volume, n.volume)); assert all(abs(p - q) < 1e-3 for p, q in zip((*b.size,), (*n.bounding_box().size,)))
export_step(n, CAD + "/step/archive/battery-holder-relief/battery_holder_relief.step")
q = Rot(180, 0, 0) * n; e = q.bounding_box(); q = Pos(-e.center().X, -e.center().Y, -e.min.Z) * q   # plate side down
export_stl(q, CAD + "/step/archive/battery-holder-relief/battery_holder_relief.stl", tolerance=.02, angular_tolerance=.15)
if len(sys.argv) > 2: export_stl(n, sys.argv[2], tolerance=.02, angular_tolerance=.1)   # in robot position, for the swing check
