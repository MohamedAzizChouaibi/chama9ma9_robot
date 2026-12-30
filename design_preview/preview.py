"""PREVIEW ONLY: industrial look on the real 80% robot. Reads the simulation meshes, writes only into design_preview/.
Run: blender -b --factory-startup -P preview.py -- [shot,shot] [samples] [scale%]
Millimetres, base frame of the URDF (X forward, Y left, Z up, origin at hip-roll height)."""
import bpy,sys,os,math,numpy as np,openvdb as vdb
from mathutils import Matrix,Vector
HERE=os.path.dirname(os.path.abspath(__file__)); ROOT=os.path.dirname(HERE)
MSH=ROOT+'/simulation/spotmicro_mg996r_description/meshes/'
a=sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else []
SHOTS=(a[0] if a else 'hero').split(','); SPP=int(a[1]) if len(a)>1 else 48; PCT=int(a[2]) if len(a)>2 else 60
bpy.ops.wm.read_factory_settings(use_empty=True)
sc=bpy.context.scene; S=.01                      # 1 blender unit = 100 mm
# ------------------------------------------------------------------ materials
def mat(n,rgb,rough=.5,coat=0,emit=0,metal=0):
    m=bpy.data.materials.new(n); m.use_nodes=True; b=m.node_tree.nodes['Principled BSDF']
    b.inputs['Base Color'].default_value=(*rgb,1); b.inputs['Roughness'].default_value=rough; b.inputs['Metallic'].default_value=metal
    b.inputs['Coat Weight'].default_value=coat
    if emit: b.inputs['Emission Color'].default_value=(*rgb,1); b.inputs['Emission Strength'].default_value=emit
    return m
LIGHT=mat('shell',(.62,.63,.62),.42); DARK=mat('graphite',(.030,.032,.036),.5); FRAME=mat('frame',(.012,.012,.014),.55)
ACC=mat('accent',(.80,.12,.012),.4); ICE=mat('ice',(.75,.9,1.),.3,0,3.5); RED=mat('tail',(1.,.02,.01),.3,0,2.5); GLASS=mat('glass',(.003,.003,.004),.06,1); SERVO=mat('servo',(.02,.021,.025),.35); RUB=mat('rubber',(.010,.010,.011),.8); METAL=mat('metal',(.55,.56,.58),.3,0,0,1)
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
VOL={}; GR={}; CR=14.; WALL=1.5
def surf(name,f,lo,hi,mt,h=.6,M=None):
    ax=[np.arange(lo[i],hi[i]+h,h,dtype=np.float32) for i in range(3)]; X,Y,Z=np.meshgrid(*ax,indexing='ij')
    d=np.asarray(f(X,Y,Z),np.float32); d=np.clip(d,-3,3)
    for i in range(3):
        for e in (0,-1): ix=[slice(None)]*3; ix[i]=e; d[tuple(ix)]=np.maximum(d[tuple(ix)],.3)
    GR[name]=(d,np.array(lo,float),h); g=vdb.FloatGrid(3.); g.copyFromArray(d); p,q=g.convertToQuads(0.); p=p*h+np.array(lo)
    VOL[name]=VOL.get(name,0)+float((d<0).sum())*h**3/1000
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
# ------------------------------------------------------------------ hard-surface helpers
def planes(X,Y,Z,P,k=1.6):
    """convex solid from (nx,|ny|,nz,point) planes with softly broken edges"""
    A=np.abs(Y); d=None
    for n,p in P:
        n=np.array(n,float);n/=np.linalg.norm(n); e=n[0]*(X-p[0])+n[1]*(A-p[1])+n[2]*(Z-p[2]); d=e if d is None else smax(d,e,k)
    return d
def bar(u,v,cu,cv,wid,ln,skew=0.):
    """one straight slot: width along u, length along v, slanted ends"""
    x=u-cu-skew*(v-cv); q0=np.abs(x)/math.sqrt(1+skew*skew)-wid/2; q1=np.abs(v-cv)-ln/2; return np.maximum(q0,q1)
def cuts(d,L,keep=None,k=.4):
    c=np.minimum.reduce(L); c=c if keep is None else np.maximum(c,keep); return smax(d,-c,k)
line=lambda X:-14+.10*X                      # one rising line, tail to visor
def plate(X,Y,Z): return rbox(0*X,Y,Z,(0,0,-9),(1e3,55.4,35.4),14.)
def two(name,sh,lo,hi,upper=None,lower=None,acc=ACC,accf=None):
    f=lambda g:(lambda X,Y,Z:(g or (lambda d,*_:d))(sh(X,Y,Z),X,Y,Z))
    surf(name,lambda X,Y,Z:smax(f(upper)(X,Y,Z),line(X)+1.0-Z,.5),lo,hi,LIGHT); surf(name+'_low',lambda X,Y,Z:smax(f(lower)(X,Y,Z),Z-line(X)+1.0,.5),lo,hi,DARK)
    surf(name+'_line',lambda X,Y,Z:np.maximum(sh(X,Y,Z)+.35,np.abs(Z-line(X))-.95),lo,hi,acc)
# ------------------------------------------------------------------ body
BP=[((0,0,1),(0,0,30.5)),((0,.633,.774),(0,57.3,9)),((0,1,0),(0,57.3,0)),((0,.875,-.485),(0,57.3,-22)),((0,0,-1),(0,0,-46))]
def bodysh(X,Y,Z):
    d=planes(X,Y,Z,BP); s=np.maximum(d,-(d+WALL)); s=np.maximum(s,-np.maximum(plate(X,Y,Z),44.4-np.abs(X)))
    A=np.abs(Y); return smax(s,smin(np.abs(X)-44.3,np.maximum(np.abs(X)-97,A-34+.10*np.maximum(np.abs(X)-50,0)),1.5),.6)
def bodytop(d,X,Y,Z):
    A=np.abs(Y); up=20-Z
    front=[bar(X,A,46+9.5*i,10.5-i*.8,3.6-.35*i,17-2.4*i,.55) for i in range(5)]           # pairs that taper toward the head
    rear=[bar(X,Y,-49-13*i,0,2.6,46-9*i,0.) for i in range(4)]                             # single full-width louvres at the back
    side=[bar(X,Z,-31+9.2*i,13.2+.5*i,2.2+.38*i,8.5+1.7*i,-.6) for i in range(7)]          # flank vents that grow toward the front
    d=cuts(d,[np.maximum(np.minimum.reduce(front+rear),up)]); return cuts(d,[np.maximum(np.minimum.reduce(side),np.maximum(38-A,0*A-1))])
two('body',bodysh,(-99,-60,-49),(99,60,33),bodytop)
# RPLIDAR C1 stand-in (about 56 x 56 x 41 mm) on a flat deck
surf('lidar_ring',lambda X,Y,Z:np.maximum(np.maximum(rbox(X,Y,0*Z,(0,0,0),(31.5,31.5,1e3),13),-rbox(X,Y,0*Z,(0,0,0),(28.6,28.6,1e3),11)),np.abs(Z-31.6)-1.6),(-34,-34,28),(34,34,35),ACC)
surf('lidar_base',lambda X,Y,Z:rbox(X,Y,Z,(0,0,40),(27.8,27.8,9.5),6),(-30,-30,29),(30,30,51),DARK)
cyl_=lambda X,Y,Z,r,a,b:np.maximum(np.sqrt(X*X+Y*Y)-r,np.maximum(a-Z,Z-b))
surf('lidar_glass',lambda X,Y,Z:cyl_(X,Y,Z,24.4,49,66),(-28,-28,47),(28,28,68),GLASS); surf('lidar_cap',lambda X,Y,Z:smax(np.sqrt(X*X+Y*Y)-25.6,np.maximum(65-Z,Z-71.5),2),(-28,-28,63),(28,28,73),DARK)
# ------------------------------------------------------------------ sensor head
HP=[((.276,0,.961),(103,0,30.5)),((.28,.57,.77),(103,57.3,9)),((.345,.938,0),(103,57.3,0)),((.3,.8,-.5),(103,57.3,-20)),((.34,0,-.94),(103,0,-45)),((.80,.30,.42),(163,0,8)),((.86,.32,-.40),(163,0,6)),((1,0,0),(159.5,0,0))]
def headsolid(X,Y,Z): return planes(X,Y,Z,HP)
band=lambda X,Y,Z:np.maximum(np.maximum(line(X)+1.0-Z,Z-line(X)-12.),117+.7*(Z-line(X))-X)
def headsh(X,Y,Z):
    d=headsolid(X,Y,Z); s=np.maximum(np.maximum(d,-(d+WALL)),103.-X); return smax(s,-(band(X,Y,Z)-.2),.4)
def chin(d,X,Y,Z):
    A=np.abs(Y); return cuts(d,[bar(Z+.0*X,A,-15-5.6*i,4+(11-1.9*i),2.3,22-3.8*i,0.) for i in range(4)],np.maximum(138-X,2.2-A))
def crown(d,X,Y,Z):
    A=np.abs(Y); return cuts(d,[bar(X,A,113+7.5*i,33-2.6*i,2.0,15-3*i,-.45) for i in range(3)],10-Z)
two('head',headsh,(101,-60,-49),(166,60,34),crown,chin,ICE)
surf('visor',lambda X,Y,Z:np.maximum(np.maximum(headsolid(X,Y,Z)+1.3,-(headsolid(X,Y,Z)+3.)),band(X,Y,Z)-.6),(101,-60,-20),(166,60,34),GLASS,.5)
zc=line(158.)+5.6
prim('cylinder',(158.2,0,zc),1,DARK,axis=(1,0,0),name='lens_body',radius=5.0,depth=3.4,vertices=64); prim('torus',(159.9,0,zc),1,METAL,axis=(1,0,0),name='lens_ring',major_radius=4.5,minor_radius=.45,major_segments=64); prim('uv_sphere',(159.2,0,zc),3.9,GLASS,(.4,1,1),name='lens',segments=48,ring_count=24)
# ------------------------------------------------------------------ rear module
RP=[((-.15,0,.989),(-103,0,30.5)),((-.2,.6,.775),(-103,57.3,9)),((-.2,.98,0),(-103,57.3,0)),((-.2,.84,-.5),(-103,57.3,-20)),((-.2,0,-.98),(-103,0,-45)),((-.95,.08,.30),(-134,0,0)),((-.90,.08,-.43),(-134,0,-8))]
def rearsh(X,Y,Z): d=planes(X,Y,Z,RP); return np.maximum(np.maximum(d,-(d+WALL)),X+103.)
def grille(d,X,Y,Z): return cuts(d,[bar(Z,Y,-1+5.2*i,-14+3.5*i,2.4,44-7*i,0.) for i in range(4)],X+116)
two('rear',rearsh,(-140,-60,-49),(-101,60,34),grille,None,RED)
# ------------------------------------------------------------------ real parts and legs
for i,vf in enumerate(stl('base_frame')): tris('frame%d'%i,vf,FRAME)
PO=(0,27.5,-10.75);KN=(11.056,29,-85.936)
Lg={k:stl('L_'+k) for k in('coxa','thigh','shin','foot','coxa_servo','thigh_servo','shin_servo')}
thigh=sorted(Lg['thigh'],key=lambda v:-v[0][:,1].max()); COVER,LIMB,DISC=thigh[0],thigh[1],thigh[2]
h=.55; lo=(-34,8,-104); hi=(36,70,32); ax=[np.arange(lo[i],hi[i]+h,h,dtype=np.float32) for i in range(3)]; shp=tuple(len(v) for v in ax)
CS=meshsdf(COVER,lo,shp,h)
def poly(X,Z,P):
    P=np.array(P,float); d=None
    for a_,b_ in zip(P,np.roll(P,-1,0)):                      # clockwise in (x,z)
        t=b_-a_; n=np.array([-t[1],t[0]])/np.hypot(*t); e=(X-a_[0])*n[0]+(Z-a_[1])*n[1]; d=e if d is None else smax(d,e,1.5)
    return d
FP=[(-15,-4),(-9,20),(19,20),(23,8),(23,-52),(14,-66),(3,-66)]
QP=[(-24,-10),(-13,20),(18,20),(33,-4),(33,-30),(23,-66),(3,-66)]
def cap(P,y1,ch):
    def f(X,Y,Z):
        p=poly(X,Z,P); o=smax(smax(p,Y-y1-.03*(Z+30),1.),(p+(Y-y1)*ch)/math.hypot(1,ch)+3.,1.); return np.maximum(np.maximum(o,-(o+1.6)),47.-Y),p
    return f
FCAP=cap(FP,59.5,1.0); QCAP=cap(QP,62.,1.3)
def carrier(P): return lambda X,Y,Z:np.maximum(CS,-np.maximum(poly(X,Z,P)+3.2,44.-Y))   # original cover, opened under the new panel
def fpanel(X,Y,Z):
    d,p=FCAP(X,Y,Z); L=[bar(Z,X,8-8.6*i,5+1.1*i,2.2+.32*i,19-1.0*i,.55) for i in range(7)]; return cuts(d,L,np.maximum(p+5.2,54-Y))
def qpanel(X,Y,Z):                                            # open truss: three different triangles left by two diagonal ribs
    d,p=QCAP(X,Y,Z); r1=np.abs((X-4)*.80+(Z+6)*.60)-2.3; r2=np.abs((X-12)*.88-(Z+34)*.47)-2.3
    return smax(d,-np.maximum(smax(p+7.,-np.minimum(r1,r2),1.5),50-Y),.4)
PARTS={}
for n,f,m in(('front_cover',carrier(FP),DARK),('rear_cover',carrier(QP),DARK),('front_panel',fpanel,LIGHT),('rear_panel',qpanel,LIGHT)): PARTS[n]=surf(n,f,lo,hi,m,h).data; bpy.data.objects.remove(bpy.data.objects[n])
Rx=lambda v:Matrix.Rotation(v,4,'X');Ry=lambda v:Matrix.Rotation(v,4,'Y');Tr=lambda p:Matrix.Translation(Vector(p)*S);MIR=Matrix.Diagonal((1,-1,1,1))
POSE={'front_left':(.06,.86,0),'front_right':(.06,.60,0),'rear_left':(.06,.58,0),'rear_right':(.06,.84,0)}
def kneefor(p,H=-164.):
    f=lambda k:-10.75+(KN[2]*math.cos(p)-KN[0]*math.sin(p))-93.2*math.cos(p+k); lo_,hi_=-2.2,-p
    for _ in range(50):
        m=(lo_+hi_)/2; lo_,hi_=(m,hi_) if f(m)>H else (lo_,m)
    return m
for k in list(POSE): POSE[k]=(POSE[k][0],POSE[k][1],kneefor(POSE[k][1]))
zmin=[]
for leg,(ro,pi_,kn) in POSE.items():
    fr='front' in leg; side=1 if 'left' in leg else -1; X0=71.8 if fr else -75.8
    A=(Matrix() if side>0 else MIR)@Tr((X0,39,0))@Rx(ro); B=A@Tr(PO)@Ry(pi_); K=B@Tr(KN)@Ry(kn)
    for k in Lg['coxa']: tris(leg+'_coxa',k,FRAME,A)
    for k,M in(('coxa_servo',A),('thigh_servo',B),('shin_servo',K)): tris(leg+k,Lg[k][0],SERVO,M)
    tris(leg+'_limb',LIMB,DARK,B); tris(leg+'_disc',DISC,METAL,B)
    for q in('cover','panel'):
        o=bpy.data.objects.new(leg+'_'+q,PARTS[('front_' if fr else 'rear_')+q]); sc.collection.objects.link(o); o.matrix_world=B
    yk=COVER[0][COVER[0][:,2]<-80][:,1].max()
    prim('cylinder',(KN[0],yk+.5,KN[2]),1,METAL,axis=(0,1,0),name=leg+'_cap',M=B,radius=6.6,depth=1.8,vertices=6); prim('torus',(KN[0],yk+.3,KN[2]),1,ACC,axis=(0,1,0),name=leg+'_capring',M=B,major_radius=9.2,minor_radius=.8,major_segments=64)
    tris(leg+'_shin',Lg['shin'][0],DARK,K); f=tris(leg+'_foot',Lg['foot'][0],RUB,K)
    zmin.append((leg,min((f.matrix_world@v.co).z for v in f.data.vertices)*100))
print('FEET',[(l,round(z,1)) for l,z in zmin]); GZ=min(z for _,z in zmin)*S
print('VOLUME cm3',{k:round(v,1) for k,v in VOL.items()}); cv=sum(v*(2 if 'cover' in k or 'panel' in k else 1) for k,v in VOL.items() if k not in('lidar_base','lidar_glass','lidar_cap','visor')); print('new shells cm3',round(cv,1))
def vol(vf):
    v=vf[0];t=np.array(vf[1]);return abs(np.einsum('ij,ij->i',v[t[:,0]],np.cross(v[t[:,1]],v[t[:,2]])).sum()/6000)
print('old shells cm3',round(sum(vol(k) for k in stl('base_covers'))+4*vol(COVER),1))
# ------------------------------------------------------------------ studio
def area(p,look,size,e,col):
    l=bpy.data.lights.new('a','AREA'); l.energy=e; l.size=size; l.color=col; o=bpy.data.objects.new('a',l); sc.collection.objects.link(o); o.location=p; o.rotation_euler=(Vector(look)-Vector(p)).to_track_quat('-Z','Y').to_euler()
area((3.5,4.5,6),(0,0,0),3.5,420,(1,.98,.95)); area((4,-5,2.5),(0,0,0),4,150,(.85,.92,1)); area((-6,1.5,4.5),(0,0,.3),2.5,330,(1,1,1)); area((1.5,5,.6),(0,0,-.5),3,60,(1,1,1))
w=bpy.data.worlds.new('w'); sc.world=w; w.use_nodes=True; w.node_tree.nodes['Background'].inputs[0].default_value=(.80,.84,.88,1); w.node_tree.nodes['Background'].inputs[1].default_value=.6
prof=[(-60,0),(9,0)]+[(9+8*math.sin(t),8-8*math.cos(t)) for t in np.linspace(.05,math.pi/2,40)]+[(17,60)]
pv=[(x,y,z) for x,z in prof for y in(-90,90)]; SW=add('sweep',np.array(pv)/S,[[2*i,2*i+1,2*i+3,2*i+2] for i in range(len(prof)-1)],mat('floor',(.62,.63,.64),.7))
if 'check' in SHOTS:
    # ---- checks: do real parts dig into the new shells?
    def dig(name,pts):
        d,lo_,h_=GR[name]; i=np.round((pts-lo_)/h_).astype(int); ok=((i>=0)&(i<np.array(d.shape))).all(1); i=i[ok]; return max(0.,-float(d[i[:,0],i[:,1],i[:,2]].min())) if len(i) else 0.
    def rot(v,ax,t):
        c_,s_=math.cos(t),math.sin(t); return v@(np.array([[1,0,0],[0,c_,-s_],[0,s_,c_]]) if ax=='x' else np.array([[c_,0,s_],[0,1,0],[-s_,0,c_]])).T
    olo=(-140,-62,-52); oshp=(500,207,145)
    bc=stl('base_covers'); od=np.minimum.reduce([meshsdf(k,olo,oshp,.6) for k in bc]); GR['ORIGINAL']=(od,np.array(olo,float),.6)
    BODY=['ORIGINAL','body','body_low','head','head_low','rear','rear_low']; fr=np.vstack([v for v,_ in stl('base_frame')])
    print('CHECK frame (mm deep)',{n:round(dig(n,fr),2) for n in BODY})
    hipv=np.vstack([v for k in('coxa','coxa_servo') for v,_ in Lg[k]]); thv=np.vstack([v for k in('thigh','thigh_servo') for v,_ in Lg[k]]); w_={}
    for X0 in(71.8,-75.8):
        for ro in np.linspace(-.785,.785,9):
            q=rot(hipv,'x',ro)+(X0,39,0); sets=[('hip',q)]
            for pi_ in np.linspace(-1.047,2.094,13): sets.append(('thigh',rot(rot(thv,'y',pi_)+PO,'x',ro)+(X0,39,0)))
            for nm,q in sets:
                for sg in(1,-1):
                    for n in BODY:
                        e=dig(n,q*(1,sg,1)); k=(nm,n)
                        if e>.3 and e>w_.get(k,(0,))[0]: w_[k]=(round(e,2),'roll %.2f'%ro)
    print('CHECK legs vs body',w_ or 'clear')
    shv=np.vstack([v for k in('shin','shin_servo','foot') for v,_ in Lg[k]]); GR['old_cover']=(CS,np.array(lo,float),h)
    print('CHECK shin vs thigh cover',{n:[(round(t,2),round(dig(n,rot(shv,'y',t)+KN),1)) for t in np.linspace(-2.27,.35,9)] for n in('old_cover','front_cover','rear_cover','front_panel','rear_panel')})
    sys.stdout.flush(); os._exit(0)
sc.render.engine='CYCLES'; sc.cycles.samples=SPP; sc.cycles.use_denoising=True; sc.cycles.device='CPU'; sc.view_settings.view_transform='AgX'; sc.view_settings.look='AgX - Medium High Contrast'
sc.render.resolution_x,sc.render.resolution_y=1920,1280; sc.render.resolution_percentage=PCT
cam=bpy.data.cameras.new('c'); cam.lens=70; co=bpy.data.objects.new('c',cam); sc.collection.objects.link(co); sc.camera=co
V={'hero':(36,15,10.6,(.12,0,-.32)),'side':(90,4,10.0,(.05,0,-.42)),'front':(9,8,9.6,(.6,0,-.35)),'rear':(148,17,10.2,(-.1,0,-.35)),'top':(66,52,10.8,(.05,0,-.2)),'head':(32,12,4.9,(1.2,.1,-.1)),'leg':(118,8,5.2,(-.85,.6,-.4))}
for n in SHOTS:
    az,el,d,l=V[n]; az,el=map(math.radians,(az,el)); co.location=Vector(l)+d*Vector((math.cos(el)*math.cos(az),math.cos(el)*math.sin(az),math.sin(el))); co.rotation_euler=(Vector(l)-co.location).to_track_quat('-Z','Y').to_euler()
    SW.matrix_world=Matrix.Translation((0,0,GZ))@Matrix.Rotation(az+math.pi,4,'Z')
    sc.render.filepath=HERE+'/'+n+'.png'; bpy.ops.render.render(write_still=True)
