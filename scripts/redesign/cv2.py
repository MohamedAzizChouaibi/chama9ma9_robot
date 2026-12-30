import os as _os; _HERE=_os.path.dirname(_os.path.abspath(__file__)); _ROOT=_os.path.dirname(_os.path.dirname(_HERE))  # paths made local
import sys;sys.argv=['x','none'];sys.path.insert(0,_HERE)
from lim import *
from build import S
orig=trimesh.load(S+'L_HindLimb_v2.0.stl').apply_transform(hind)
o=16-9
alt={'T+':('Cover_Top',M(P,[-90,0,o])),'T-':('Cover_Top',M([[0,0,-1],[-1,0,0],[0,1,0]],[90,0,o])),'B-':('Cover_Bottom',M([[0,0,-1],[1,0,0],[0,-1,0]],[90,0,-16-9])),'B+':('Cover_Bottom',M([[0,0,1],[-1,0,0],[0,-1,0]],[-90,0,-16-9]))}
for k,(n,X) in alt.items():
    c=G(n,X)
    for nm,m in (('new',coxa[0][1]),('orig',orig)):
        print(k,nm,[(s,x>0,q,round(iv(Rm(m if s>0 else m.copy().apply_transform(np.diag([1,-1,1,1])) ,q*s,[1,0,0],[x,s*YR,0]),c),1)) for s in(1,) for x in(XF,XR) for q in(-45,0,45)])
