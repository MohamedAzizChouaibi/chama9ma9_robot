import os as _os; _HERE=_os.path.dirname(_os.path.abspath(__file__)); _ROOT=_os.path.dirname(_os.path.dirname(_HERE))  # paths made local
import trimesh,numpy as np,os
from trimesh.creation import box,cylinder,cone,extrude_polygon
from shapely.geometry import Polygon,Point
from shapely.ops import unary_union
import trimesh.transformations as T
S=_ROOT+'/original_design/';O=_HERE+'/output/parts/';_os.makedirs(O,exist_ok=True)
L=lambda n:trimesh.load(S+n+'_v2.0.stl')
# ---- MG996R seat parameters (mm)
BODY=40.7; HOLE=49.5; SHAFT=10.2; CLR=0.4      # SHAFT = shaft centre to hole midpoint
SEAT=14.5; WEB=2.5                              # flange underside -> hub face of 25T disc; web between
def bx(x,y,z): return box(bounds=np.array([x,y,z]).T)
def cyl(ax,c,r,a,b,r2=None):
    """cylinder/cone along axis ax through c (other two coords), from a to b"""
    n=64
    if r2 is None: m=cylinder(r,abs(b-a),sections=n); m.apply_translation([0,0,(a+b)/2])
    else:
        t=np.linspace(0,2*np.pi,n,endpoint=False);p=np.c_[np.cos(t),np.sin(t)]
        m=trimesh.convex.convex_hull(np.r_[np.c_[p*r,np.full(n,a)],np.c_[p*r2,np.full(n,b)]])
    # map z->ax with right-handed permutation
    P={'z':[[1,0,0],[0,1,0],[0,0,1]],'y':[[0,1,0],[0,0,1],[1,0,0]],'x':[[0,0,1],[1,0,0],[0,1,0]]}[ax]
    M=np.eye(4);M[:3,:3]=P
    m.apply_transform(M);k='xyz'.index(ax);t=np.zeros(3);t[[i for i in range(3) if i!=k]]=c;m.apply_translation(t);return m
U=lambda a:trimesh.boolean.union(a,engine='manifold')
D=lambda a,b:trimesh.boolean.difference([a]+b,engine='manifold')
def horn(c,z0,side,pocket=None):
    """M3 25T disc mount in a web z0..z0+WEB; screws countersunk from z0 face, disc on far face. """
    cx,cy=c;q=[cyl('z',c,4.8,z0-.5,z0+WEB+.1)]
    for a in range(4):
        p=(cx+7*np.cos(a*np.pi/2),cy+7*np.sin(a*np.pi/2))
        q+=[cyl('z',p,1.6,z0-.5,z0+WEB+.1),cyl('z',p,3.1+.01,z0-.01,z0+1.5,1.6)]
    if pocket: q.append(cyl('z',c,pocket/2,z0+WEB,z0+WEB+4))
    return q
new={}
# ---- coxa (HindLimb): roll servo seat + pitch disc
m=L('L_HindLimb');sx=10.75;mid=sx-SHAFT
fill=[cyl('y',(x,z),1.2,-13.5,1.6) for x in (-24.25,24.25) for z in (22.5,32.5)]
post=[bx((-28.25,-20.25),(-16.5,-13),(17,37.5)),bx((20.25,28.25),(-16.5,-13),(17,37.5))]
m=U([m]+fill+post)
g=BODY/2+CLR
cut=[bx((mid-g,mid+g),(-26,15),(17.3,45))]
cut+=[cyl('y',(mid+s*HOLE/2,z),1.25,-17,0) for s in (-1,1) for z in (22.5,32.5)]
new['L_HindLimb']=D(m,cut+horn((0,-2.75),0,1))
# ---- upper leg (MidLimb): pitch servo seat + knee disc
m=L('L_MidLimb');sx=51.2;mid=sx-SHAFT
def sect(z): 
    s=m.section(plane_origin=[0,0,z],plane_normal=[0,0,1]);p=[Polygon(d[:,:2]) for d in s.discrete];p=max(p,key=lambda q:q.area);return Polygon(p.exterior).buffer(0)
base=sect(36)
slabs=[]
zs=np.arange(36.6,39.81,.2)
for a,b in zip(zs[:-1],zs[1:]):
    p=sect(min(b,39.75)); f=p.buffer(9,quad_segs=32).buffer(-9.0,quad_segs=32).intersection(base).intersection(Point(-52,0).buffer(26))
    f=f.simplify(.02).buffer(0);f=f if f.geom_type=='Polygon' else max(f.geoms,key=lambda q:q.area)
    slabs.append(extrude_polygon(Polygon(f.exterior).simplify(.02),b-a+.02,engine="earcut").apply_translation([0,0,a-.01]));slabs[-1].merge_vertices()
fill=[cyl('z',(x,y),1.2,9.6,z) for x,z in ((16.2,29.8),(64.7,24.8)) for y in (2.18,12.18)]
fill+=[cyl('z',(-46.27,1.72),1.2,35,38),cyl('z',(-41.67,5.57),1.2,33.2,38)]
m=U([m]+fill+slabs)
knee=(-56.22,-6.64)
cut=[bx((mid-g,mid+g),(7.18-10.1,30),(-5,45)),horn(knee,34.8,1,20.8)]
cut=[cut[0]]+cut[1]+[cyl('z',(mid+s*HOLE/2,y),1.25,8 if s>0 else 9.8,z) for s,z in ((-1,31),(1,26)) for y in (2.18,12.18)]
new['L_MidLimb']=D(m,cut)
# ---- upper-leg cover: clearance holes for the shared flange screws, tab trimmed for the servo body
m=L('L_MidLimbCover')
zc=74.83-(mid+HOLE/2)
new['L_MidLimbCover']=D(m,[cyl('y',(x-1.45,zc),1.65,-24,-17) for x in (2.18,12.18)]+[bx((-3.6,17),(-24,6.0),(74.83-(mid+g),30))])
# ---- lower leg (Wrist): knee servo seat
m=L('L_Wrist');sx=-55.5;mid=sx+SHAFT
fill=[cyl('y',(x,z),1.1,3.5,18.45) for x in (-69,-20.5) for z in (10,20)]
m=U([m]+fill)
cut=[bx((mid-g,mid+g),(-10.45,30),(-2,25.3))]+[cyl('y',(mid+s*HOLE/2,z),1.25,3.4,19) for s in (-1,1) for z in (10,20)]
new['L_Wrist']=D(m,cut)
# ---- shoulder plates carrying the roll discs
for n,cs in (('F_O_Shoulder',((38.64,9.25),(-39.36,9.25))),('B_I_Shoulder',((38.94,8.87),(-39.06,8.87)))):
    q=[]
    for c in cs:q+=horn(c,0,1)
    new[n]=D(L(n),q)
for n in list(new):
    if n.startswith('L_'):
        r=new[n].copy();r.apply_transform(np.diag([1,-1,1,1]));
        if r.volume<0:r.invert()
        new['R_'+n[2:]]=r
for n in ('F_I_Shoulder','B_O_Shoulder','Butt_Empty','Head_RPiCam','Chassis_Baseplate','Chassis_Side','Cover_Top','Cover_Bottom','Foot'): new[n]=L(n)
# ---- MG996R reference body. origin: shaft axis, flange underside; shaft +z, body towards -x
def servo():
    c=-SHAFT
    b=U([bx((c-BODY/2,c+BODY/2),(-9.85,9.85),(-27,10)),D(bx((c-27,c+27),(-9.85,9.85),(0,2.5)),[cyl('z',(c+s*HOLE/2,y),2.2,-1,4) for s in(-1,1) for y in(-5,5)]),cyl('z',(0,0),2.95,9,15.5)]);return b
def disc():
    return D(U([cyl('z',(0,0),4.5,SEAT-2,SEAT+.1),cyl('z',(0,0),10,SEAT,SEAT+2.5)]),[cyl('z',(0,0),2.95,SEAT-3,SEAT+1.2),cyl('z',(0,0),1.5,SEAT-3,SEAT+4)]+[cyl('z',(7*np.cos(a),7*np.sin(a)),1.5,SEAT-1,SEAT+4) for a in np.arange(4)*np.pi/2])
new['ref_MG996R']=servo();new['ref_25T_disc']=disc()
# ---- fit tester: same seat + same disc socket
t=U([bx((-35,25),(-13,13),(-3,0)),bx((-SHAFT-29,-SHAFT-20),(-10,10),(-3,15)),bx((-SHAFT+20,-SHAFT+29),(-10,10),(-3,15)),cyl('z',(40,0),13.5,-3,2.5),bx((20,40),(-6,6),(-3,0))])
t=D(t,[bx((-SHAFT-g,-SHAFT+g),(-20,20),(0,20))]+[cyl('z',(-SHAFT+s*HOLE/2,y),1.25,1,16) for s in(-1,1) for y in(-5,5)]+[c for c in horn((40,0),-3,1,20.8)])
new['FitTester_MG996R']=t
for th in (.5,1.0):
    p=D(bx((-4.2,4),(-9.5,9.5),(0,th)),[cyl('z',(0,y),1.7,-1,3) for y in(-5,5)]);new['FlangeShim_%.1fmm'%th]=p
import shrink; shrink.apply(new)     # 80 % legs and body
if __name__=='__main__':
    for n,m in new.items():
        m.merge_vertices();o=S+n+'_v2.0.stl'
        v0=trimesh.load(o).volume/1000 if os.path.exists(o) else 0
        print('%-20s wt=%s bodies=%d vol %.1f -> %.1f ext %s'%(n,m.is_watertight,len(m.split(only_watertight=False)),v0,m.volume/1000,m.extents.round(1)),flush=True)
        m.export(O+n+'.stl')
