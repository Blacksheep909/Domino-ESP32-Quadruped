# Smallest gap (mm) between the swinging parts of one leg and its battery holder, mesh to mesh.
# gap.py <folder of part meshes> <leg> <holder.stl or -> <angles> [holder shift y,z]
import sys,glob,os,numpy as np,trimesh,fcl
D,leg,hol=sys.argv[1:4]; sh=[float(v) for v in sys.argv[5].split(',')] if len(sys.argv)>5 else [0,0,0]
back='back' in leg; y0=0 if 'right' in leg else 124.75
def bvh(m):
    b=fcl.BVHModel(); b.beginModel(len(m.faces),len(m.vertices)); b.addSubModel(m.vertices,m.faces); b.endModel(); return b
if hol=='-':
    for f in glob.glob(D+'/body__battery_holder__*.stl'):
        m=trimesh.load(f)
        if (m.bounds[0][0]<100)==back: H=m
else:
    H=trimesh.load(hol)
    if not back: H.apply_translation([335,0,0])
H.apply_translation(sh); ho=fcl.CollisionObject(bvh(H)); P=[]
ALL=glob.glob(D+f'/{leg}__*.stl')
for f in ALL:
    m=trimesh.load(f)
    if m.bounds[1][0]<H.bounds[0][0]-8 or m.bounds[0][0]>H.bounds[1][0]+8: continue
    P.append((os.path.basename(f).split('__')[1],bvh(m)))
for d in map(float,sys.argv[4].split(',')):
    a=np.radians(d); R=np.array([[1,0,0],[0,np.cos(a),-np.sin(a)],[0,np.sin(a),np.cos(a)]]); c=np.array([0,y0,10.5]); t=fcl.Transform(R,c-R@c); out=[]
    for n,b in P:
        r=fcl.DistanceResult(); g=fcl.distance(fcl.CollisionObject(b,t),ho,fcl.DistanceRequest(True),r)
        out.append((round(max(g,0),2),n,[round(float(v),1) for v in r.nearest_points[1]]))
    print(leg,'holder %+g,%+g,%+g'%tuple(sh),'hip %+g'%d,sorted(out)[:2],flush=True)
