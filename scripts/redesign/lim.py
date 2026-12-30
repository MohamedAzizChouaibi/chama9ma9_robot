import os as _os; _HERE=_os.path.dirname(_os.path.abspath(__file__)); _ROOT=_os.path.dirname(_os.path.dirname(_HERE))  # paths made local
import sys;sys.path.insert(0,_HERE)
from asm import *
import trimesh.transformations as T, fast_simplification
def simp(m): return m
def iv(a,b):
    if (a.bounds[0]>b.bounds[1]).any() or (b.bounds[0]>a.bounds[1]).any(): return 0.
    return trimesh.boolean.intersection([a,b],engine='manifold',check_volume=False).volume
G=lambda n,X:ld(n).apply_transform(X)
sv='ref_MG996R'
def Rm(m,ang,ax,pt=(0,0,0),t=(0,0,0)):
    m=m.copy();m.apply_transform(T.rotation_matrix(np.radians(ang),ax));m.apply_translation(np.add(pt,t));return m
base=[(n,G(n,X)) for n,X in F]
print('base overlaps:')
import itertools
for (a,x),(b,y) in itertools.combinations(base,2):
    v=iv(x,y)
    if v>1: print('  ',a,b,round(v,1))
coxa=[('coxa',G('L_HindLimb',hind)),('rollsv',G(sv,s_roll))]
thigh=[('mid',G('L_MidLimb',mid)),('cov',G('L_MidLimbCover',cov)),('pitsv',G(sv,s_pit))]
shin=[('wrist',G('L_Wrist',wri)),('knsv',G(sv,s_kn)),('foot',G('Foot',foot))]
which=sys.argv[1]
if which=='knee':
    for q in range(-130,131,10):
        r={}
        for a,m in shin:
            mm=Rm(m,q,[0,1,0],KN)
            for b,n in thigh+[(c,Rm(k,0,[0,1,0],-PO)) for c,k in coxa]:
                v=iv(mm,n)
                if v>2: r[a+'/'+b]=round(v)
        print('knee',q,r,flush=True)
if which=='roll':
    for X,nm in((XF,'F'),(XR,'R')):
        for q in range(-60,61,10):
            r={}
            for a,m in coxa+[(a,Rm(m,0,[1,0,0],PO)) for a,m in thigh]:
                mm=Rm(m,q,[1,0,0],[X,YR,0])
                for b,n in base:
                    v=iv(mm,n)
                    if v>2: r[a+'/'+b]=round(v)
            print('roll',nm,q,r,flush=True)
if which=='pitch':
    for X,nm in((XF,'F'),(XR,'R')):
        for q in range(-120,121,15):
            r={}
            for a,m in thigh:
                mm=Rm(m,q,[0,1,0],PO)
                for b,n in coxa:
                    v=iv(mm,n)
                    if v>2:r[a+'/'+b]=round(v)
                mm=mm.copy();mm.apply_translation([X,YR,0])
                for b,n in base:
                    v=iv(mm,n)
                    if v>2:r[a+'/'+b]=round(v)
            print('pitch',nm,q,r,flush=True)
