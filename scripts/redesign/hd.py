import os as _os; _HERE=_os.path.dirname(_os.path.abspath(__file__)); _ROOT=_os.path.dirname(_os.path.dirname(_HERE))  # paths made local
import sys;sys.path.insert(0,_HERE)
from asm import *; from cyl import cyls
import trimesh.transformations as T
def iv(a,b): return trimesh.boolean.intersection([a,b],engine='manifold').volume
base=[(n,ld(n).apply_transform(X)) for n,X in F if not n.startswith('Cover')]
for n,d in(('Head_RPiCam',-26),('Butt_Empty',-4.4)):
    m=ld(n);R=T.rotation_matrix(np.radians(d),[1,0,0]);m.apply_transform(R)
    print(n,m.bounds.round(2).tolist())
    for c in cyls(m):
        if c[0]=='y' and c[1]=='HOLE' and c[5]>90: print('  ',c)
    for z in np.arange(m.bounds[1,2]-30,m.bounds[1,2],8):
        s=m.section(plane_origin=[0,0,z],plane_normal=[0,0,1]); print('  z',z.round(1),[ (q[:,0].min().round(1),q[:,0].max().round(1),q[:,1].min().round(1),q[:,1].max().round(1)) for q in s.discrete])
