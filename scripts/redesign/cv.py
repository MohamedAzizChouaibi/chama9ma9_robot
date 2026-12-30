import os as _os; _HERE=_os.path.dirname(_os.path.abspath(__file__)); _ROOT=_os.path.dirname(_os.path.dirname(_HERE))  # paths made local
import sys;sys.path.insert(0,_HERE)
from asm import *
def iv(a,b): return trimesh.boolean.intersection([a,b],engine='manifold').volume
base=[(n,ld(n).apply_transform(X)) for n,X in F if not n.startswith('Cover')]
for off in (15.75,16):
  tops={'t+':M(P,[-90,0,off-9]),'t-':M([[0,0,-1],[-1,0,0],[0,1,0]],[90,0,off-9])}
  bots={'b+':M([[0,0,1],[-1,0,0],[0,-1,0]],[-90,0,-off-9]),'b-':M([[0,0,-1],[1,0,0],[0,-1,0]],[90,0,-off-9])}
  T={k:ld('Cover_Top').apply_transform(x) for k,x in tops.items()};B={k:ld('Cover_Bottom').apply_transform(x) for k,x in bots.items()}
  for k,m in {**T,**B}.items(): print(off,k,{n:round(iv(m,b),1) for n,b in base if iv(m,b)>.5})
  for a in T:
    for b in B: print(off,a,b,round(iv(T[a],B[b]),1))
# heads: tab plane angle from face normals
for n in('Head_RPiCam','Butt_Empty'):
    m=ld(n);z=m.bounds[1,2];s=(m.triangles_center[:,2]>z-22)&(np.abs(m.face_normals[:,0])<.01)&(m.area_faces>20)
    nn=m.face_normals[s];print(n,[(round(np.degrees(np.arctan2(q[2],q[1])),2),round(ar,1),c.round(1).tolist()) for q,ar,c in zip(nn,m.area_faces[s],m.triangles_center[s])][:14])
    # small-hole centres: vertices of short edges on tabs
