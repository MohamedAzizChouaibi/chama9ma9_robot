"""PREVIEW ONLY, industrial series (S silver, Y yellow). Was: looks A Vector, B Isogrid, C Capsule, D Field, and three that match and carry a servo arm: E Stride, F Ranger, G Forge on the real 80% robot. Reads the simulation meshes, writes only into design_preview/.
Run: blender -b --factory-startup -P pro.py -- S|Y [shot,shot] [samples] [scale%]
Millimetres, base frame of the URDF (X forward, Y left, Z up, origin at hip-roll height)."""
import bpy,sys,os,math,numpy as np,openvdb as vdb
from mathutils import Matrix,Vector
HERE=os.path.dirname(os.path.abspath(__file__)); ROOT=os.path.dirname(HERE)
MSH=ROOT+'/simulation/spotmicro_mg996r_description/meshes/'
a=sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else []
import json; DS=a.pop(0) if a else 'Y1'; LEG=int(DS[1:] or 1); DS=DS[0]; SHOTS=(a[0] if a else 'hero').split(','); SPP=int(a[1]) if len(a)>1 else 48; PCT=int(a[2]) if len(a)>2 else 60
bpy.ops.wm.read_factory_settings(use_empty=True)
sc=bpy.context.scene; S=.01                      # 1 blender unit = 100 mm
# ------------------------------------------------------------------ materials
def mat(n,rgb,rough=.5,coat=0,emit=0,metal=0):
    m=bpy.data.materials.new(n); m.use_nodes=True; b=m.node_tree.nodes['Principled BSDF']
    b.inputs['Base Color'].default_value=(*rgb,1); b.inputs['Roughness'].default_value=rough; b.inputs['Metallic'].default_value=metal
    b.inputs['Coat Weight'].default_value=coat
    if emit: b.inputs['Emission Color'].default_value=(*rgb,1); b.inputs['Emission Strength'].default_value=emit
    return m
YEL=DS=='Y'
SHELL=mat('shell',(.80,.42,.002) if YEL else (.33,.345,.375),.36 if YEL else .40,.12); BLK=mat('black',(.016,.0165,.018),.46); LOW=mat('low',(.016,.0165,.018) if YEL else (.055,.06,.067),.46); CALF=BLK if YEL else SHELL; FRAME=mat('frame',(.012,.012,.014),.5)
GLASS=mat('glass',(.003,.003,.004),.05,1); ICE=mat('ice',(.8,.92,1.),.3,0,3.); RED=mat('tail',(1.,.02,.01),.3,0,2.); SERVO=BLK; RUB=mat('rubber',(.010,.010,.011),.85); METAL=mat('metal',(.62,.63,.65),.28,0,0,1); INK=mat('ink',(.02,.02,.022) if YEL else (.90,.91,.92),.5); WALL=1.5; CR=14.
# ------------------------------------------------------------------ SDF helpers
def smin(a,b,k): h=np.clip(.5+.5*(b-a)/k,0,1); return b+(a-b)*h-k*h*(1-h)
def smax(a,b,k): return -smin(-a,-b,k)
def ell(X,Y,Z,c,r):
    x,y,z=(X-c[0])/r[0],(Y-c[1])/r[1],(Z-c[2])/r[2]; k0=np.sqrt(x*x+y*y+z*z)+1e-6
    k1=np.sqrt((x/r[0])**2+(y/r[1])**2+(z/r[2])**2)+1e-6; return k0*(k0-1)/k1
def rbox(X,Y,Z,c,h,r):
    q=[np.abs(P-c[i])-(h[i]-r) for i,P in enumerate((X,Y,Z))]
    return np.sqrt(sum(np.maximum(v,0)**2 for v in q))+np.minimum(np.maximum(np.maximum(q[0],q[1]),q[2]),0)-r
def cone(X,Y,Z,A,B,ra,rb):
    A=np.array(A,float);d=np.array(B)-A; t=np.clip(((X-A[0])*d[0]+(Y-A[1])*d[1]+(Z-A[2])*d[2])/(d@d),0,1)
    return np.sqrt((X-A[0]-t*d[0])**2+(Y-A[1]-t*d[1])**2+(Z-A[2]-t*d[2])**2)-(ra+(rb-ra)*t)
def sstep(a,b,x): t=np.clip((x-a)/(b-a),0,1); return t*t*(3-2*t)
def slots(u,v,p,w,cen,L,grad=1.):
    """tapered slots every p along u; each one has its own centre and half length, so no two match"""
    i=np.round(u/p); return np.abs(u/p-i)*p/grad-w*np.sqrt(np.clip(1-((v-cen(i))/L(i))**2,0,1))
def slotcut(d,s,k=.5): return smax(d,-(s+.0),k)
VOL={}; AREA={}; BOX={}; GR={}; CR=14.; WALL=1.5
def surf(name,f,lo,hi,mt,h=.6,M=None):
    ax=[np.arange(lo[i],hi[i]+h,h,dtype=np.float32) for i in range(3)]; part=lambda ax0:np.clip(np.asarray(f(*np.meshgrid(ax0,*ax[1:],indexing='ij')),np.float32),-3,3)
    d=np.concatenate([part(c) for c in np.array_split(ax[0],12)]) if name.startswith(('hull','face','light','rear')) else part(ax[0])      # big parts in slices, to save memory
    for i in range(3):
        for e in (0,-1): ix=[slice(None)]*3; ix[i]=e; d[tuple(ix)]=np.maximum(d[tuple(ix)],.3)
    GR[name]=(d,np.array(lo,float),h); g=vdb.FloatGrid(3.); g.copyFromArray(d); p,q=g.convertToQuads(0.); p=p*h+np.array(lo)
    VOL[name]=float((d<0).sum())*h**3/1000
    v=p[q]; AREA[name]=float(sum(np.linalg.norm(np.cross(v[:,i]-v[:,0],v[:,j]-v[:,0]),axis=1).sum()/2 for i,j in((1,2),(2,3)))); BOX[name]=(p.max(0)-p.min(0)).round(1).tolist()
    return add(name,p,q[:,::-1],mt,M)
def add(name,p,q,mt,M=None,smooth=True):
    me=bpy.data.meshes.new(name); me.from_pydata((np.asarray(p)*S).tolist(),[],np.asarray(q).tolist()); me.update()
    if smooth: me.shade_smooth()
    me.materials.append(mt); o=bpy.data.objects.new(name,me); sc.collection.objects.link(o)
    if M is not None: o.matrix_world=M
    return o
def stl(n):
    bpy.ops.wm.stl_import(filepath=MSH+n+'.stl'); o=bpy.context.object; me=o.data
    bpy.ops.object.mode_set(mode='EDIT'); bpy.ops.mesh.select_all(action='SELECT'); bpy.ops.mesh.remove_doubles(threshold=1e-6); bpy.ops.mesh.separate(type='LOOSE'); bpy.ops.object.mode_set(mode='OBJECT')
    out=[]
    for p in list(bpy.context.selected_objects):
        v=np.array([x.co for x in p.data.vertices])*1000; f=[list(t.vertices) for t in p.data.polygons]; out.append((v,f)); bpy.data.objects.remove(p)
    return out
def tris(name,vf,mt,M=None):
    o=add(name,vf[0],vf[1],mt,M,False); bpy.context.view_layer.objects.active=o; o.select_set(True); bpy.ops.object.shade_smooth_by_angle(angle=math.radians(32)); o.select_set(False); return o
def meshsdf(vf,lo,shape,h):
    g=vdb.FloatGrid.createLevelSetFromPolygons(((vf[0]-np.array(lo))/h).astype(np.float32),triangles=np.array(vf[1],np.uint32),transform=vdb.createLinearTransform(1.),halfWidth=8.)
    d=np.zeros(shape,np.float32); g.copyToArray(d); return d*h
def prim(kind,c,r,mt,scale=(1,1,1),axis=None,name='p',M=None,**k):
    getattr(bpy.ops.mesh,'primitive_%s_add'%kind)(**k); o=bpy.context.object; bpy.ops.object.shade_smooth_by_angle(angle=math.radians(40)); o.name=name; o.data.materials.append(mt)
    R=Vector(axis).to_track_quat('Z','Y').to_matrix().to_4x4() if axis is not None else Matrix()
    m=Matrix.Translation(Vector(c)*S)@R@Matrix.Diagonal((*[r*S*s for s in scale],1)); o.matrix_world=(M@m) if M is not None else m; return o

def bar(u,v,cu,cv,wid,ln,skew=0.):
    x=u-cu-skew*(v-cv); return np.maximum(np.abs(x)/math.sqrt(1+skew*skew)-wid/2,np.abs(v-cv)-ln/2)
def stad(u,v,cu,cv,r_,hl): return np.hypot(np.maximum(np.abs(u-cu)-hl,0),v-cv)-r_          # rounded slot along u
mn=np.minimum.reduce; mx=np.maximum.reduce
def label(t,x,z,size,mt,y=57.4,sides=(1,-1),bold=.0011,shear=0.):
    for sg in sides:
        cu=bpy.data.curves.new('label','FONT'); cu.body=t; cu.size=size*S*1.38; cu.align_x='CENTER'; cu.align_y='CENTER'; cu.extrude=.0012; cu.offset=bold; cu.shear=shear; cu.materials.append(mt); o=bpy.data.objects.new('label',cu); sc.collection.objects.link(o)
        o.matrix_world=Matrix(((-sg,0,0,x*S),(0,0,sg,sg*y*S),(0,1,0,z*S),(0,0,0,1)))
# ------------------------------------------------------------------ one continuous hull: body, neck and tail share the same loft
def hull(X,Y,Z):
    if YEL:
        A=np.abs(Y); f=sstep(100,138,X); b_=sstep(100,124,-X); w=57.3-9*f-5*b_; zt=28.3-3*f-3*b_; zb=-46+9*f+9*b_; r_=12.
        zc=(zt+zb)/2; hz=(zt-zb)/2; q0=A-(w-r_); q1=np.abs(Z-zc)-(hz-r_); d=np.sqrt(np.maximum(q0,0)**2+np.maximum(q1,0)**2)+np.minimum(np.maximum(q0,q1),0)-r_
        return smax(smax(d*.93,(X-137-.16*Z)*.98,4.),-X-120,4.)
    d=smax(rbox(0*X,Y,Z,(0,0,-8.85),(1e3,57.3,37.15),13.)*.95,np.abs(X+.5)-109.5,3.5)
    hx=sstep(104,142,X); hd=smax(rbox(X,Y,Z,(100,0,-7),(41,21.5,19.5),6.),(X-138+.30*(Z+7))*.95,2.5)
    return smin(d,hd,3.)
def plate(X,Y,Z): return rbox(0*X,Y,Z,(0,0,-9),(1e3,55.4,35.4),14.)
def skin(X,Y,Z):
    d=hull(X,Y,Z); q=np.maximum(d,-(d+WALL)); q=np.maximum(q,-np.maximum(plate(X,Y,Z),np.abs(X)-103.2))
    A=np.abs(Y); x=np.abs(X); arch=mx([50.-x,x-98.6,46.-A])                              # hip opening, bridged on top by the deck
    lowgap=mx([50.-x,x-98.6,Z-10]); return smax(q,-np.minimum(smax(arch,-(x-50.),.1),lowgap),.5)
zsplit=(lambda X:-10+0*X) if YEL else (lambda X:-13+0*X)
seam=lambda X,x0:np.abs(X-x0)-.35
def upper(X,Y,Z):
    A=np.abs(Y); d=smax(skin(X,Y,Z),zsplit(X)+.45-Z,.4)
    v=mn([bar(X,Y,sg*(58+5.2*i),0,2.4,24,0.) for sg in(1,-1) for i in range(6)]); d=smax(d,-np.maximum(v,25-Z),.3)                      # spine louvres
    fl=mn([stad(X,Z,-24,9-6.2*i,1.5,11-1.6*i) for i in range(3)]) if YEL else mn([bar(X,Z,-34+5.4*i,4,2.2,15-1.1*i,-.35) for i in range(5)]); d=smax(d,-np.maximum(fl,48-A),.35)
    return np.maximum(d,-np.minimum(np.minimum(seam(X,103.6),seam(X,-103.6)),1e3))
def lower(X,Y,Z): return np.maximum(smax(skin(X,Y,Z),Z-zsplit(X)+.45,.4),-np.minimum(seam(X,103.6),seam(X,-103.6)))
if YEL: facef=lambda X,Y,Z:np.maximum(rbox(0*X,Y,Z,(0,0,-8.5),(1e3,36.,20.),6.),118-X)
else: facef=lambda X,Y,Z:np.maximum(rbox(0*X,Y,Z,(0,0,-7),(1e3,15.5,15.),5.),124-X)
two_=lambda f:(lambda X,Y,Z:smax(f(X,Y,Z),-(facef(X,Y,Z)-.5),.5))
lo_,hi_=(-124,-60,-49),(146,60,36); HH=.62 if SPP>16 else .85
surf('hull_top',two_(upper),lo_,hi_,SHELL,HH); surf('hull_low',two_(lower),lo_,hi_,LOW,HH)
fz=1.8 if YEL else .7
surf('face',lambda X,Y,Z:np.maximum(np.maximum(hull(X,Y,Z)+fz,-(hull(X,Y,Z)+fz+1.6)),facef(X,Y,Z)),(112,-42,-36),(156,42,18),GLASS,.5)
def onface(y,z,back=0.):
    t=np.arange(110,170,.05); p=np.stack([t,0*t+y,0*t+z]); d=hull(*[v.astype(float) for v in p]); return t[np.argmax(d>-fz)]-back
def cam(y,z,r_,mt=METAL):
    x=onface(y,z); prim('cylinder',(x-.6,y,z),1,BLK,axis=(1,0,0),name='cam',radius=r_*1.18,depth=2.6,vertices=64); prim('torus',(x+.7,y,z),1,mt,axis=(1,0,0),name='camring',major_radius=r_*1.05,minor_radius=.28,major_segments=64); prim('uv_sphere',(x+.2,y,z),r_*.86,GLASS,(.45,1,1),name='lens',segments=48,ring_count=24)
if YEL:
    cam(0,3,5.2)
    for sg in(1,-1):
        cam(sg*17,3,3.4); x=onface(sg*17,-16); prim('cylinder',(x,sg*14,-17.5),1,BLK,axis=(1,0,0),name='ir',radius=2.6,depth=1.4,vertices=48); prim('cylinder',(x,sg*21,-17.5),1,BLK,axis=(1,0,0),name='ir',radius=2.6,depth=1.4,vertices=48)
        surf('light%d'%sg,lambda X,Y,Z:np.maximum(np.maximum(hull(X,Y,Z)+fz-.35,-(hull(X,Y,Z)+fz+.8)),np.maximum(rbox(0*X,Y,Z,(0,sg*30,-8.5),(1e3,.8,11.5),.7),118-X)),(114,-36,-28),(156,36,12),ICE,.4)
else:
    cam(0,-10.5,4.6); surf('light1',lambda X,Y,Z:np.maximum(np.maximum(hull(X,Y,Z)+fz-.3,-(hull(X,Y,Z)+fz+.9)),np.maximum(rbox(0*X,Y,Z,(0,0,2.),(1e3,11.5,.6),.5),124-X)),(116,-14,-4),(156,14,8),ICE,.4)
surf('rear_light',lambda X,Y,Z:np.maximum(np.maximum(hull(X,Y,Z)-.25,-(hull(X,Y,Z)+1.2)),np.maximum(rbox(0*X,Y,Z,(0,0,12),(1e3,24 if YEL else 17,.9),.8),X+104)),(-140,-30,8),(-100,30,16),RED,.4)
# payload rails: two T-slot rails with bolt holes, so any base can slide and bolt on
def rails(X,Y,Z):
    A=np.abs(Y)-20.5; d=mx([rbox(X,A,Z,(0,0,32),(49,4.2,2.6),.9),31.-Z]); d=np.maximum(d,-np.maximum(np.abs(A)-1.3,33.2-Z)); hx=X-np.round(X/12)*12; return np.maximum(d,-np.maximum(np.hypot(hx,A)-2.1,31.6-Z))
surf('rails',rails,(-52,-27,30),(52,27,36),BLK,.45)
if not YEL:
    def rollcap(X,Y,Z):
        g=np.hypot(Y,Z); d=smax(smax(g-16.3,X-9.,2.2),-X,.5); d=smax(d,-np.maximum(np.abs(g-13.4)-.45,7.6-X),.2); return smax(d,-np.maximum(mn([bar(Z,Y,-7.5+5*i,0,1.9,2*math.sqrt(max(110-(7.5-5*i)**2,1))-3) for i in range(4)]),6.8-X),.3)
    PRC=surf('roll_cap',rollcap,(-2,-18,-18),(12,18,18),LOW,.45).data; bpy.data.objects.remove(bpy.data.objects['roll_cap'])
    for fx in(1,-1):
        for sg in(1,-1): o=bpy.data.objects.new('rollcap',PRC); sc.collection.objects.link(o); o.matrix_world=Matrix.Translation((fx*(108.8 if fx>0 else 109.8)*S,sg*39*S,0))@Matrix.Diagonal((fx,1,1,1))
def screw(p,n,r_=2.1):
    n=np.array(n,float); prim('cylinder',np.array(p)-n*.25,1,BLK,axis=n,name='sc',radius=r_,depth=1.1,vertices=32); prim('cylinder',np.array(p)+n*.0,1,METAL,axis=n,name='sc',radius=r_*.62,depth=1.0,vertices=6)
for sg in(1,-1):
    for x,z in((-47,18),(47,18),(-47,-9),(47,-9)): screw((x,sg*57.35,z if not(YEL) else z),(0,sg,0),1.5)
label('CHAMA9MA9',17,4.5,5.2,INK); label('SPOTMICRO 80',17,-3.6,2.5,INK,bold=.0005)
# ------------------------------------------------------------------ real parts and legs
for i,vf in enumerate(stl('base_frame')): tris('frame%d'%i,vf,FRAME)
PO=(0,27.5,-10.75);KN=(11.056,29,-85.936)
Lg={k:stl('L_'+k) for k in('coxa','thigh','shin','coxa_servo','thigh_servo','shin_servo')}
thigh=sorted(Lg['thigh'],key=lambda v:-v[0][:,1].max()); COVER,LIMB,DISC=thigh
h=.55
def grid(lo,hi): ax=[np.arange(lo[i],hi[i]+h,h,dtype=np.float32) for i in range(3)]; return tuple(len(v) for v in ax)
TH=-math.atan2(KN[0],-KN[2]); LT=math.hypot(KN[0],KN[2]); cT,sT=math.cos(TH),math.sin(TH)      # thigh axis runs straight from hip to knee
SVA=Lg['thigh_servo'][0]; SVB=(SVA[0]*(1,-1,-1)+(0,41.6,-LT),SVA[1])                           # knee motor: same motor, turned round, lying in the thigh
lo=(-26,-4,-112); hi=(26,50,26); shp=grid(lo,hi); SA=meshsdf(SVA,lo,shp,h); SB=meshsdf(SVB,lo,shp,h)
def sampler(G_,l_,s_):
    def f(x,y,z):
        ix=[np.round((v-l_[i])/h).astype(np.int32) for i,v in enumerate((x,y,z))]; ok=np.logical_and.reduce([(ix[i]>=0)&(ix[i]<s_[i]) for i in range(3)]); v=np.full(np.shape(x),3.,np.float32); v[ok]=G_[ix[0][ok],ix[1][ok],ix[2][ok]]; return v
    return f
def cap2(p,q,ra,rb):
    p,q=np.array(p,float),np.array(q,float); d_=q-p
    return lambda X,Z:(lambda t:np.hypot(X-p[0]-t*d_[0],Z-p[1]-t*d_[1])-(ra+(rb-ra)*t))(np.clip(((X-p[0])*d_[0]+(Z-p[1])*d_[1])/(d_@d_),0,1))
def rect(X,Z,cx,cz,hx,hz,rr): return rbox(X,0*X,Z,(cx,0,cz),(hx,1e3,hz),rr)
# leg styles: 1 Spot, 2 Unitree, 3 ANYmal, 4 slotted like the robot arm. The two motors lie end to end inside the thigh in all of them
L1,L2,L3,L4=(LEG==i for i in(1,2,3,4))
def octa(X,Z,cx,cz,hx,hz,c): a_,b_=np.abs(X-cx)-hx,np.abs(Z-cz)-hz; return np.maximum(np.maximum(a_,b_),(a_+b_+c)*.7071)
def thprof(X,Z):
    if L1: return rbox(X/np.interp(-Z,[0,LT],[1.26,1.]),0*X,Z,(0,0,-LT/2-.1),(13.,1e3,LT/2+19.5),8.6)
    if L2: return smin(np.hypot(X,Z)-22.5,rect(X,Z,0,-LT/2-4,12.9,LT/2+15.5,8.6),14.)
    if L3: return np.minimum(np.minimum(np.hypot(X,Z)-21.5,np.hypot(X,Z+LT)-20.4),rect(X,Z,0,-LT/2,12.4,LT/2,1.))
    return octa(X,Z,0,-LT/2,13.,LT/2+19.4,7.)
YO=45.
def thighsolid(X,Y,Z):
    if L3: return np.minimum(smax(smax(np.minimum(np.hypot(X,Z)-21.5,np.hypot(X,Z+LT)-20.4),Y-YO,1.8),.8-Y,1.8),smax(smax(rect(X,Z,0,-LT/2,12.4,LT/2,1.),Y-43.4,2.5),1.8-Y,2.5))
    return smax(smax(thprof(X,Z),Y-YO,7. if L1 else 6. if L2 else 2.2),.8-Y,3.)
def thighshell(X,Y,Z):
    d=thighsolid(X,Y,Z); q=np.maximum(d,-(d+2.2)); q=np.maximum(q,-np.minimum(SA,SB)+.35); q=np.maximum(q,-np.maximum(np.hypot(X,Z)-11,Y-6)); q=np.maximum(q,-np.maximum(np.hypot(X,Z+LT)-11,38-Y))
    if L1: q=smax(q,-np.maximum(np.abs(np.hypot(X,Z)-10.5)-.4,44.2-Y),.2)
    if L2: q=smax(q,-np.maximum(stad(Z,X,-43,0,1.5,9.),44.-Y),.4)
    if L3: q=np.maximum(q,-np.maximum(np.minimum(np.abs(np.hypot(X,Z)-21.5)-1.0,np.abs(np.hypot(X,Z+LT)-20.4)-1.0),mn([np.abs(Y-c)-.9 for c in(8,13)])))
    if L4: q=smax(q,-np.maximum(mn([octa(X,Z,0,-24,7.6,14.5,3.5),octa(X,Z,0,-57,7.6,11.5,3.5)]),40.5-Y),.4)
    return q
def covr(X,Y,Z):                                                                       # where the coloured cover sits
    if L1: return mx([16.-Y+.0*Z,15.5-np.hypot(X,Z+LT),-(Z+LT)-3.])
    if L2: return mx([15.-Y,15.5-np.hypot(X,Z+LT),-(Z+LT)-3.])
    if L3: return mx([17.-Y,22.4-np.hypot(X,Z),21.3-np.hypot(X,Z+LT)])
    return mx([24.-Y,-(Z+LT-14.5)])
PTH=surf('thigh_shell',lambda X,Y,Z:np.maximum(thighshell(X,Y,Z)+np.where(covr(X,Y,Z)<0,0,.35),-covr(X,Y,Z)),lo,hi,BLK,h).data; bpy.data.objects.remove(bpy.data.objects['thigh_shell'])
PTC=surf('thigh_cover',lambda X,Y,Z:np.maximum(thighshell(X,Y,Z),covr(X,Y,Z)+.35),lo,hi,SHELL,h).data; bpy.data.objects.remove(bpy.data.objects['thigh_cover'])
GR['thigh_shell']=(np.minimum(GR['thigh_shell'][0],GR['thigh_cover'][0]),)+GR['thigh_shell'][1:]
def hubcap(X,Y,Z):
    g=np.hypot(X,Z); R=17.6 if L2 else 18.; d=smax(smax(g-R,Y-47.,1.4),44.6-Y,.2)
    if L3: a_=np.arctan2(Z,X); k_=np.round(a_/(math.pi/4))*(math.pi/4); u=X*np.cos(k_)+Z*np.sin(k_); v=-X*np.sin(k_)+Z*np.cos(k_); return smax(d,-np.maximum(np.hypot(u-13.4,v)-1.7,45.8-Y),.2)
    return smax(d,-np.maximum(np.minimum(np.abs(g-13.)-.6,np.abs(g-6.5)-.6),46.2-Y),.2)
CAP=L2 or L3
if CAP: PHC=surf('hub_cap',hubcap,(-20,42,-20),(20,50,20),BLK,.45).data; bpy.data.objects.remove(bpy.data.objects['hub_cap'])
# ---- calf: no motor inside, one arm on the knee horn that runs down into a thin link
CALF={1:BLK,2:SHELL,3:BLK,4:SHELL}[LEG]
def ycf(Z): t=(-Z-15)/83.; return 21.4*(1-smin(smax(t,0*t,.08),1+0*t,.08))
RX={1:([0,9,22,38,60,80,97],[13.2,12.4,8.8,6.6,5.4,4.7,4.6]),2:([0,12,24,40,62,82,97],[14.,12.6,9.2,7.2,5.6,4.6,4.8]),3:([0,14,22,97],[14.5,13.,8.,8.]),4:([0,14,40,70,97],[13.4,12.4,10.6,7.8,5.6])}[LEG]
TY={1:([0,18,40,62,97],[3.5,3.8,4.8,4.8,4.4]),2:([0,18,40,62,97],[3.5,4.,5.4,5.2,4.6]),3:([0,97],[3.5,3.5]),4:([0,18,40,97],[3.5,3.6,4.2,4.4])}[LEG]
BOW={1:3.2,2:6.5,3:0.,4:0.}[LEG]
def cxf(Z): t=np.clip((-Z-8)/92.,0,1); return BOW*np.sin(np.pi*t**.85)
def tube(X,Y,Z,R): return np.maximum(np.hypot(X,(Y-ycf(Z))*.968)-R,np.maximum(Z+24,-97-Z))
def calf(X,Y,Z):
    t=np.clip(-Z,0,97); zz=np.maximum(Z,0); p=np.hypot(X-cxf(Z),zz)-np.interp(t,*RX); q=(np.abs(Y-ycf(Z))-np.interp(t,*TY))*.965
    if L3:
        a_=smax(smax(p,np.abs(Y-21.4)-3.5,2.),-24-Z,1.5); b_=smax(rbox(X,(Y-ycf(Z))*.968,0*Z,(0,0,0),(8.2,8.2,1e3),3.),np.abs(Z+31)-9.5,1.2); c_=smax(np.hypot(X,(Y-ycf(Z))*.968)-7.4,np.maximum(Z+84,-97-Z),1.)
        return mn([smin(a_,b_,4.),c_,tube(X,Y,Z,5.4)])
    d=smax(smax(p,q,3.2 if not L4 else 1.4),-97-Z,1.)
    if L4: d=smax(d,-mn([octa(X,Z,0,-31,5.6,8.5,3.),octa(X,Z,0,-53,4.6,8.5,3.),octa(X,Z,0,-73,3.2,7.,2.)]),.6)
    return d
if LEG in(1,2): foot=lambda X,Y,Z:smin(ell(X,Y,Z,(0,0,-104.),(9.2,8.4,8.6)),cone(X,Y,Z,(0,0,-101),(cxf(np.float32(-90.)),1.4,-88),7.,6.),3.)
else: foot=lambda X,Y,Z:smin(ell(X,Y,Z,(0,0,-103.),(9.8,9.8,9.6)),cone(X,Y,Z,(0,0,-99),(0,1.4,-88),8.,7.2),3.)
slo=(-18,-14,-116); shi=(18,32,18)
def calfpart(X,Y,Z):
    d=calf(X,Y,Z)
    if LEG in(1,2): d=smax(d,-np.maximum(np.maximum(np.abs(X-cxf(Z))-1.5,np.abs(Z+50)-20),ycf(Z)+np.interp(np.clip(-Z,0,97),*TY)-.8-Y),.5)
    if L3: d=np.maximum(d,-mn([mx([np.abs(np.abs(Z+31)-5)-.5,8.-np.maximum(np.abs(X),np.abs(Y-ycf(Z)))+-.6]),mx([np.abs(X)-.5,np.abs(Z+31)-12,ycf(Z)-Y])]))
    return np.maximum(d,-np.maximum(foot(X,Y,Z)+3.,Z+93.))
calfall=calfpart
if L3: calfpart=lambda X,Y,Z:np.maximum(calfall(X,Y,Z),-np.minimum(tube(X,Y,Z,5.4)-.05,1e3))
PSH=surf('new_shin',calfpart,slo,shi,CALF,.45).data; bpy.data.objects.remove(bpy.data.objects['new_shin'])
PTB=None
if L3: PTB=surf('tube',lambda X,Y,Z:np.maximum(tube(X,Y,Z,5.4),-np.maximum(foot(X,Y,Z)+3.,Z+93.)),slo,shi,METAL,.45).data; bpy.data.objects.remove(bpy.data.objects['tube'])
PFT=surf('new_foot',lambda X,Y,Z:smax(np.maximum(foot(X,Y,Z),-np.maximum(calf(X,Y,Z)-.1,-96.6-Z)),Z+92.,.8),(-14,-14,-116),(14,14,-82),RUB,.45).data; bpy.data.objects.remove(bpy.data.objects['new_foot'])
clo=(-32,6,-42); chi=(32,31,22); CX=mn([meshsdf(k,clo,grid(clo,chi),h) for k in Lg['coxa']+Lg['coxa_servo']])
def hub(X,Y,Z): g=np.hypot(X,Z+10.75); return np.maximum(smax(np.maximum(g-21.0,19.4-g),np.maximum(17.3-Y,Y-27.6),.4),-(CX-.3))
PHB=surf('hip_hub',hub,clo,chi,METAL if not YEL else BLK,h).data; bpy.data.objects.remove(bpy.data.objects['hip_hub'])
Rx=lambda v:Matrix.Rotation(v,4,'X');Ry=lambda v:Matrix.Rotation(v,4,'Y');Tr=lambda p:Matrix.Translation(Vector(p)*S);MIR=Matrix.Diagonal((1,-1,1,1))
def kneefor(p,H=-166.):
    f=lambda k:-10.75+(KN[2]*math.cos(p)-KN[0]*math.sin(p))-93.2*math.cos(p+k); a_,b_=-2.2,-p
    for _ in range(50):
        m=(a_+b_)/2; a_,b_=(m,b_) if f(m)>H-10.75 else (a_,m)
    return m
POSE={'front_left':(.05,.74),'front_right':(.05,.52),'rear_left':(.05,.55),'rear_right':(.05,.76)}
for leg,(ro,pi_) in POSE.items():
    kn=kneefor(pi_); side=1 if 'left' in leg else -1; X0=71.8 if 'front' in leg else -75.8
    A=(Matrix() if side>0 else MIR)@Tr((X0,39,0))@Rx(ro); B=A@Tr(PO)@Ry(pi_); K=B@Tr(KN)@Ry(kn)
    T=B@Ry(TH)
    for k in Lg['coxa']: tris(leg+'_coxa',k,FRAME,A)
    tris(leg+'s1',Lg['coxa_servo'][0],SERVO,A); tris(leg+'s2',SVA,SERVO,T); tris(leg+'s3',SVB,SERVO,T); tris(leg+'_disc',(DISC[0]+(0,40.1,0),DISC[1]),METAL,B)
    for nm_,dt_,M_ in(('_thigh',PTH,T),('_cover',PTC,T),('_shin',PSH,K),('_foot',PFT,K),('_hub',PHB,A))+((('_cap',PHC,T),) if CAP else ())+((('_tube',PTB,K),) if L3 else ()): o=bpy.data.objects.new(leg+nm_,dt_); sc.collection.objects.link(o); o.matrix_world=M_
    prim('cylinder',(0,25.2,0),1,BLK,axis=(0,1,0),name='kcap',M=K,radius=8.4,depth=1.4,vertices=64); prim('cylinder',(0,25.9,0),1,METAL,axis=(0,1,0),name='kbolt',M=K,radius=3.,depth=1.3,vertices=6)
GZ=min((o.matrix_world@v.co).z for o in sc.objects if o.name.endswith('_foot') for v in o.data.vertices)
NOTPRINT=[k for k in VOL if k.startswith(('light','rear_light'))]; MULT=dict(new_shin=4,new_foot=4,thigh_shell=4,thigh_cover=4,hip_hub=4,hub_cap=4,tube=4,roll_cap=4)
json.dump(dict(vol=dict(VOL),area=dict(AREA),box=dict(BOX),notprint=NOTPRINT,mult=MULT),open(HERE+'/parts_leg_'+DS+str(LEG)+'.json','w'))

if 'check' in SHOTS:
    def dig(name,pts):
        d,lo_,h_=GR[name]; i=np.round((pts-lo_)/h_).astype(int); ok=((i>=0)&(i<np.array(d.shape))).all(1); i=i[ok]; return max(0.,-float(d[i[:,0],i[:,1],i[:,2]].min())) if len(i) else 0.
    def rot(v,ax,t):
        c_,s_=math.cos(t),math.sin(t); return v@(np.array([[1,0,0],[0,c_,-s_],[0,s_,c_]]) if ax=='x' else np.array([[c_,0,s_],[0,1,0],[-s_,0,c_]])).T
    BODY=('hull_top','hull_low','face','rails'); PV=lambda me,k=12:np.array([v.co for v in me.vertices])[::k]/S; VS=lambda *ks:np.vstack([v for k in ks for v,_ in Lg[k]])
    fr=np.vstack([v for v,_ in stl('base_frame')]); print('CHECK frame (mm deep)',{n:round(dig(n,fr),2) for n in BODY})
    hipv=np.vstack([VS('coxa','coxa_servo'),PV(PHB)]); T2B=lambda v:rot(v,'y',TH); thv=np.vstack([T2B(np.vstack([SVA[0],SVB[0],PV(PTH),PV(PTC)]+([PV(PHC)] if CAP else []))),DISC[0]+(0,40.1,0)]); shn=np.vstack([PV(PSH),PV(PFT)])
    def sets(p_,k_): return np.vstack([hipv,rot(thv,'y',p_)+PO,rot(rot(shn,'y',k_)+KN,'y',p_)+PO])
    walk=[sets(p_,k_) for p_ in(.4,.65,.9,1.15) for k_ in(-1.7,-1.0)]; full=[sets(p_,k_) for p_ in np.linspace(-1.047,2.094,9) for k_ in(-2.27,-1.1,.35)]
    print('REST hip parts vs body (mm deep)',{n:round(max(dig(n,(hipv+(X0,39,0))*(1,sg,1)) for X0 in(71.8,-75.8) for sg in(1,-1)),2) for n in BODY})
    for X0 in(71.8,-75.8):
        d,lo_,h_=GR['hull_top']; w=hipv+(X0,39,0); i=np.round((w-lo_)/h_).astype(int); ok=((i>=0)&(i<np.array(d.shape))).all(1); w,i=w[ok],i[ok]; q=d[i[:,0],i[:,1],i[:,2]]; k=q.argmin(); print('REST nearest',X0,'gap',round(float(q[k]),2),'at',w[k].round(1))
    for nm,S_ in(('walking poses',walk),('all poses',full)):
        for dirn in('inward','outward'):
            hit=None
            for ro in np.arange(0,.79,.0524):
                for X0 in(71.8,-75.8):
                    for q in S_:
                        w=rot(q,'x',-ro if dirn=='inward' else ro)+(X0,39,0)
                        for sg in(1,-1):
                            for n in BODY:
                                if hit is None and dig(n,w*(1,sg,1))>.3: hit=(round(math.degrees(ro)),n,'front' if X0>0 else 'rear')
                if hit: break
            if hit and S_ is walk:
                a_=math.radians(hit[0]+2); X0=71.8 if hit[2]=='front' else -75.8; d,lo_,h_=GR[hit[1]]; out=[]
                for q in S_:
                    for nn,part in(('hip',q[:len(hipv)]),('thigh',q[len(hipv):len(hipv)+len(thv)]),('calf',q[len(hipv)+len(thv):])):
                        w=rot(part,'x',-a_ if dirn=='inward' else a_)+(X0,39,0); i=np.round((w-lo_)/h_).astype(int); ok=((i>=0)&(i<np.array(d.shape))).all(1)
                        if ok.any(): v=d[tuple(i[ok].T)]; out.append((round(float(v.min()),2),nn,w[ok][v.argmin()].round(0).tolist()))
                print('LEAN touch',dirn,sorted(out)[:3])
            print('LEAN %-14s %-8s first touch: %s'%(nm,dirn,hit or 'none up to 45 deg'),flush=True)
    print('CHECK motors vs thigh shell (mm deep)',round(max(dig('thigh_shell',SVA[0]),dig('thigh_shell',SVB[0])),2)); GR['mA']=(SA,np.array(lo,float),h); print('CHECK hip motor vs knee motor',round(dig('mA',SVB[0]),2),'gap along thigh',round(float(SVB[0][:,2].max()*-1+SVA[0][:,2].min()),1))
    B2T=lambda v:rot(v,'y',-TH); cv=np.vstack([PV(PSH,3),PV(PFT,3)]+([PV(PTB,3)] if L3 else [])); GR['mB']=(SB,np.array(lo,float),h)
    print('CHECK calf vs thigh and motors by knee angle',{round(math.degrees(t)):round(max(dig(n,B2T(rot(cv,'y',t)+KN)) for n in('thigh_shell','mA','mB')),2) for t in np.linspace(-2.27,.35,14)})
    th=np.vstack([PV(PTH,4),PV(PTC,4),SVB[0]]); print('CHECK thigh vs hip bracket, worst (negative = clear)',round(max(-float(sampler(CX,clo,grid(clo,chi))(*(rot(T2B(th),'y',t)+PO).T).min()) for t in np.linspace(-1.047,2.094,13)),2))
    sys.stdout.flush(); os._exit(0)
# ------------------------------------------------------------------ arm on the rails
ARMOBJ=[]
if any('arm' in q for q in SHOTS):
    n0=set(sc.objects); ZB=37.
    def acyl(X,Y,Z,r0,r1,z0,z1,k=1.): return smax(np.hypot(X,Y)-(r0+(r1-r0)*np.clip((Z-z0)/(z1-z0),0,1)),np.maximum(z0-Z,Z-z1),k)
    def abase(X,Y,Z):
        q=np.clip((Z-ZB)/34,0,1); flare=np.hypot(X,Y)-(31+15*(1-q)**2.2); A,B=np.abs(X),np.abs(Y); fin=np.maximum(np.abs(A-B)*.7071-(5+3*(1-q)),(A+B)*.7071-(33+28*(1-q)**1.9)); foot=smax(np.hypot(A-43,B-43)-8,Z-ZB-5,1.5)
        d=smax(smin(smin(flare,fin,7),foot,4),np.maximum(ZB+.2-Z,Z-ZB-34),1.2); return np.maximum(d,-np.maximum(np.hypot(A-43,B-43)-2.4,ZB+3-Z))
    def aplate(X,Y,Z):
        A,B=np.abs(X),np.abs(Y); d=smin(mx([rbox(X,Y,0*Z,(0,0,0),(30,30,1e3),6.)]),mn([cap2((0,0),(sx*43,sy*43),10.,7.5)(X,Y) for sx in(1,-1) for sy in(1,-1)]),6.); d=smax(d,np.abs(Z-36.1)-1.6,.5); return np.maximum(d,-(np.hypot(A-43,B-43)-1.8))
    surf('arm_plate',aplate,(-56,-56,33),(56,56,39),METAL,.5)
    surf('arm_base',abase,(-58,-58,34),(58,58,76),BLK,.6)
    ZS=ZB+34+30
    def turret(X,Y,Z):
        d=acyl(X,Y,Z,30,29,ZB+34.8,ZB+44,1.5); ears=smax(np.maximum(np.hypot(X,np.maximum(ZS-Z,0)*.55+np.maximum(Z-ZS,0))-19,ZB+38-Z),np.abs(np.abs(Y)-19.5)-3.6,1.2); return smin(d,ears,4)
    surf('arm_turret',turret,(-34,-34,68),(34,34,124),BLK,.6)
    def link(P,ang): return Matrix.Translation(Vector(P)*S)@Matrix.Rotation(ang,4,'Y')          # local +Z runs along the link
    t1,t2,t3=math.radians(-24),math.radians(74),math.radians(112); L1,L2=112.,112.
    P1=(0,0,ZS); P2=(L1*math.sin(t1),0,ZS+L1*math.cos(t1)); P3=(P2[0]+L2*math.sin(t2),0,P2[2]+L2*math.cos(t2)); P4=(P3[0]+44*math.sin(t3),0,P3[2]+44*math.cos(t3))
    def lower(X,Y,Z):                                            # twin plates with a long slot
        w=17.5-6*np.sin(np.pi*np.clip(Z/L1,0,1)); o=smin(np.hypot(X,Z)-18,smin(np.hypot(X,Z-L1)-15,np.maximum(np.abs(X-3*np.sin(np.pi*np.clip(Z/L1,0,1)))-w+2,np.abs(Z-L1/2)-L1/2),5),5)
        pl=smax(o,np.abs(np.abs(Y)-11.5)-3.,1.2); web=np.maximum(np.maximum(o+3,np.abs(Y)-11.5),np.abs(Z-L1/2-3)-22); sl=np.hypot(X-3,np.maximum(np.abs(Z-L1/2-3)-22,0))-4.2; return np.maximum(np.minimum(pl,web),-sl)
    surf('arm_lower',lower,(-24,-18,-22),(24,18,L1+20),SHELL,.6,link(P1,t1))
    surf('arm_elbow',lambda X,Y,Z:smin(smax(np.hypot(X,Z)-13,np.abs(Y)-20,1.5),smax(np.sqrt(X**2+Y**2)-np.where(Z<-6,21-.022*(Z+6)**2,21.),np.maximum(-34-Z,Z-19),2.),6),(-26,-26,-38),(26,26,22),BLK,.6,link(P2,t2))
    def fore(X,Y,Z):
        t=np.clip((Z-20)/(L2-34),0,1); tube=smax(np.hypot(X,Y)-(20.5-7*t),np.maximum(20-Z,Z-(L2-10)),1.); disc=smax(np.hypot(X,Z-L2)-17,np.abs(np.abs(Y)-15)-2.6,1.2); d=smin(tube,disc,9); d=np.maximum(d,-np.maximum(np.hypot(X,Z-L2)-18.5,np.abs(Y)-12.2)); slot=np.maximum(np.hypot(Y,np.maximum(np.abs(Z-54)-9,0))-5.,8-np.abs(X)); return smax(d,-np.maximum(slot,16-np.hypot(X,Y)*1.-0),.5)
    surf('arm_fore',fore,(-25,-25,17),(25,25,L2+20),SHELL,.6,link(P2,t2))
    surf('arm_wrist',lambda X,Y,Z:smin(smax(np.hypot(X,Z)-13,np.abs(Y)-11.6,1.5),acyl(X,Y,Z,15.5,14.5,8,40,1.5),4),(-20,-20,-16),(20,20,43),BLK,.6,link(P3,t3))
    def palm(X,Y,Z): o=np.maximum(np.maximum(np.abs(Y)-21,np.abs(Z-14)-15),(np.abs(Y)+np.abs(Z-14))*.7071-19.5); return smax(o,np.abs(X)-7.5,1.2)
    surf('arm_palm',palm,(-10,-24,-4),(10,24,32),SHELL,.5,link(P4,t3))
    def finger(X,Y,Z): B=np.abs(Y); d=np.minimum(np.minimum(cone(X,B,Z,(0,11,24),(0,27,42),4.6,4.2),cone(X,B,Z,(0,27,42),(0,15,80),4.8,3.4)),cone(X,B,Z,(0,4,30),(0,21,50),2.4,2.4)); return smax(np.maximum(d,-1e3),np.abs(X)-4.2,1.)
    surf('arm_fingers',finger,(-7,-36,16),(7,36,88),BLK,.5,link(P4,t3))
    def sbox(M,c,sz): surf('arm_servo%d'%len(sc.objects),lambda X,Y,Z:smin(rbox(X,Y,Z,c,sz,1.2),rbox(X,Y,Z,(c[0],c[1],c[2]),(sz[0]*.98,sz[1]*.12,sz[2]*1.33),.8),.3),tuple(c[i]-sz[i]*1.5-2 for i in range(3)),tuple(c[i]+sz[i]*1.5+2 for i in range(3)),SERVO,.6,M)
    sbox(link(P1,math.radians(118)),(0,-41,7),(9.9,18.5,20.3)); sbox(link(P2,t1),(0,-37,-9),(9.9,18.5,20.3))
    for nm_,P_,y0_,y1_ in(('arm_col1',P1,-27,-14),('arm_col2',P2,-24,-10)): surf(nm_,lambda X,Y,Z:smax(np.hypot(X,Z)-13.,np.maximum(y0_-Y,Y-y1_),1.),(-16,y0_-3,-16),(16,y1_+3,16),BLK,.6,link(P_,0)); sbox(link(P4,t3),(-13.5,0,12),(8.,6.2,11.5)); sbox(link(P3,t3),(-13.,0,20),(8.,6.2,11.5))

    ARMOBJ=[o for o in sc.objects if o not in n0]
    print('arm_plate_g vol area',VOL['arm_plate'],AREA['arm_plate'])

# ------------------------------------------------------------------ studio
import gc; GR.clear(); SA=SB=CX=None; gc.collect()          # free the working grids before rendering
def area(p,look,size,e,col=(1,1,1)):
    l=bpy.data.lights.new('a','AREA'); l.energy=e; l.size=size; l.color=col; o=bpy.data.objects.new('a',l); sc.collection.objects.link(o); o.location=p; o.rotation_euler=(Vector(look)-Vector(p)).to_track_quat('-Z','Y').to_euler()
area((2.5,3.5,6.5),(0,0,0),4,520); area((5.5,-4.5,2.5),(0,0,0),3.5,210,(.92,.96,1)); area((-6,2.5,4),(0,0,.2),2.5,300); area((1,6,1.),(0,0,-.5),2.5,110)
w=bpy.data.worlds.new('w'); sc.world=w; w.use_nodes=True; w.node_tree.nodes['Background'].inputs[0].default_value=(.93,.95,1,1); w.node_tree.nodes['Background'].inputs[1].default_value=.62
prof_=[(-60,0),(9,0)]+[(9+8*math.sin(t),8-8*math.cos(t)) for t in np.linspace(.05,math.pi/2,40)]+[(17,60)]
SW=add('sweep',np.array([(x,y,z) for x,z in prof_ for y in(-90,90)])/S,[[2*i,2*i+1,2*i+3,2*i+2] for i in range(len(prof_)-1)],mat('floor',(.86,.865,.87),.6))
sc.render.engine='CYCLES'; sc.cycles.samples=SPP; sc.cycles.use_denoising=True; sc.cycles.device='CPU'; sc.view_settings.view_transform='Khronos PBR Neutral'; sc.view_settings.exposure=-.35
sc.render.resolution_x,sc.render.resolution_y=1920,1280; sc.render.resolution_percentage=PCT
cam_=bpy.data.cameras.new('c'); cam_.lens=85; co=bpy.data.objects.new('c',cam_); sc.collection.objects.link(co); sc.camera=co
V={'hero':(40,20,12.7,(.10,0,-.60)),'low':(32,6,12.0,(.10,0,-.52)),'side':(90,3,11.6,(.06,0,-.62)),'rear':(146,18,12.2,(-.05,0,-.5)),'arm':(38,13,17.8,(.15,0,.33)),'leg':(58,8,6.6,(.62,.8,-.98))}
for n in SHOTS:
    for o in ARMOBJ: o.hide_render='arm' not in n
    az,el,d,l=V[n]; az,el=map(math.radians,(az,el)); co.location=Vector(l)+d*Vector((math.cos(el)*math.cos(az),math.cos(el)*math.sin(az),math.sin(el))); co.rotation_euler=(Vector(l)-co.location).to_track_quat('-Z','Y').to_euler()
    SW.matrix_world=Matrix.Translation((0,0,GZ))@Matrix.Rotation(az+math.pi,4,'Z'); sc.render.filepath=HERE+'/leg_'+DS+str(LEG)+'_'+n+'.png'; bpy.ops.render.render(write_still=True)
