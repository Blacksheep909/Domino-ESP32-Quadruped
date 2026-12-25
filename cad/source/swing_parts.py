# Writes the parts near the battery holders as meshes for swing_gap.py: swing_parts.py <robot.step> <folder>   (build123d)
from build123d import *
import os,sys
out=sys.argv[2]; s=import_step(sys.argv[1]); n=0
def walk(c,g=''):
    global n
    for k in c.children:
        if k.children: walk(k,k.label); continue
        b=k.bounding_box(); near=(b.min.X<40) or (b.max.X>257)
        if g.startswith('leg') or (g in('body','head','reference_parts') and near):
            export_stl(k,f'{out}/{g}__{k.label}__{n}.stl',tolerance=.02,angular_tolerance=.1); n+=1
walk(s); print(n)
