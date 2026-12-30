"""PREVIEW ONLY: looks A Vector, B Isogrid, C Capsule, D Field, and three that match and carry a servo arm: E Stride, F Ranger, G Forge on the real 80% robot. Reads the simulation meshes, writes only into design_preview/.
Run: blender -b --factory-startup -P designs.py -- A|B|C|D [shot,shot] [samples] [scale%]
Millimetres, base frame of the URDF (X forward, Y left, Z up, origin at hip-roll height)."""
import bpy,sys,os,math,numpy as np,openvdb as vdb
from mathutils import Matrix,Vector
HERE=os.path.dirname(os.path.abspath(__file__)); ROOT=os.path.dirname(HERE)
MSH=ROOT+'/simulation/spotmicro_mg996r_description/meshes/'
a=sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else []
import json; DS=a.pop(0) if a else 'A'; SHOTS=(a[0] if a else 'hero').split(','); SPP=int(a[1]) if len(a)>1 else 48; PCT=int(a[2]) if len(a)>2 else 60
bpy.ops.wm.read_factory_settings(use_empty=True)
sc=bpy.context.scene; S=.01                      # 1 blender unit = 100 mm
# ------------------------------------------------------------------ materials
def mat(n,rgb,rough=.5,coat=0,emit=0,metal=0):
    m=bpy.data.materials.new(n); m.use_nodes=True; b=m.node_tree.nodes['Principled BSDF']
    b.inputs['Base Color'].default_value=(*rgb,1); b.inputs['Roughness'].default_value=rough; b.inputs['Metallic'].default_value=metal
    b.inputs['Coat Weight'].default_value=coat
    if emit: b.inputs['Emission Color'].default_value=(*rgb,1); b.inputs['Emission Strength'].default_value=emit
    return m
PAL={'A':((.62,.63,.62),(.030,.032,.036),(.80,.12,.012)),'B':((.30,.29,.27),(.022,.023,.025),(.36,.62,.02)),'C':((.80,.81,.82),(.012,.028,.065),(.02,.22,.75)),'D':((.085,.135,.085),(.020,.021,.021),(.85,.36,.015)),'E':((.006,.235,.56),(.018,.018,.020),(.62,.64,.66)),'F':((.80,.80,.78),(.020,.020,.022),(.84,.165,.010)),'G':((.84,.165,.010),(.018,.018,.020),(.62,.64,.66))}[DS]; LID=DS in 'ABCD'
LIGHT=mat('shell',PAL[0],.42 if DS!='B' else .36,0,0,.55 if DS=='B' else 0); LINK=mat('link',{'F':(.84,.165,.010)}.get(DS,PAL[0]),.42); JOINT=mat('joint',{'F':(.80,.80,.78)}.get(DS,PAL[1]),.45); DARK=mat('graphite',PAL[1],.5); FRAME=mat('frame',(.012,.012,.014),.55); ACC=mat('accent',PAL[2],.4)
ICE=mat('ice',(.75,.9,1.),.3,0,3.5); RED=mat('tail',(1.,.02,.01),.3,0,2.5); GLASS=mat('glass',(.003,.003,.004),.06,1); SERVO=mat('servo',(.02,.021,.025),.35); RUB=mat('rubber',(.010,.010,.011),.8); METAL=mat('metal',(.55,.56,.58),.3,0,0,1)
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
    ax=[np.arange(lo[i],hi[i]+h,h,dtype=np.float32) for i in range(3)]; X,Y,Z=np.meshgrid(*ax,indexing='ij')
    d=np.asarray(f(X,Y,Z),np.float32); d=np.clip(d,-3,3)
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
line={'A':lambda X:-14+.10*X,'B':lambda X:-27+0*X,'C':lambda X:-25+6*np.sin(X/62),'D':lambda X:-17+0*X}.get(DS)
def plate(X,Y,Z): return rbox(0*X,Y,Z,(0,0,-9),(1e3,55.4,35.4),14.)
def two(name,sh,lo,hi,upper=None,lower=None,acc=ACC,accf=None):
    f=lambda g:(lambda X,Y,Z:(g or (lambda d,*_:d))(sh(X,Y,Z),X,Y,Z))
    surf(name,lambda X,Y,Z:smax(f(upper)(X,Y,Z),line(X)+1.0-Z,.5),lo,hi,LIGHT); surf(name+'_low',lambda X,Y,Z:smax(f(lower)(X,Y,Z),Z-line(X)+1.0,.5),lo,hi,DARK)
    surf(name+'_line',lambda X,Y,Z:np.maximum(sh(X,Y,Z)+.35,np.abs(Z-line(X))-.95),lo,hi,acc)
# ------------------------------------------------------------------ body
def shell(solid,wall=None):
    """hollow a body solid, keep the real frame clear, leave the hips open"""
    w=wall or WALL
    def f(X,Y,Z):
        d=solid(X,Y,Z); s=np.maximum(d,-(d+w)); s=np.maximum(s,-np.maximum(plate(X,Y,Z),44.4-np.abs(X)))
        A=np.abs(Y); return smax(s,smin(np.abs(X)-44.3,np.maximum(np.abs(X)-97,A-34+.10*np.maximum(np.abs(X)-50,0)),1.5 if DS!='C' else 9),.6)
    return f
def iso(u,v,p,rib):
    """isogrid: three rib families; negative inside the triangular windows"""
    d=None
    for a_ in(0,math.pi/3,2*math.pi/3):
        t=(u*math.sin(a_)+v*math.cos(a_))/p; e=np.abs(t-np.round(t))*p; d=e if d is None else np.minimum(d,e)
    return rib-d
def dots(u,v,p,rad):
    """hex pattern of round holes whose radius fades out"""
    q=p*math.sqrt(3)/2; j=np.round(v/q); d=1e9
    for dj in(-1,0,1):
        jj=j+dj; o=(jj%2)*p/2; i=np.round((u-o)/p); cu,cv=i*p+o,jj*q; R=rad(cu,cv); d=np.minimum(d,np.where(R>.7,np.hypot(u-cu,v-cv)-R,9.))
    return d
def lens(x,z,r_=1.):
    prim('cylinder',(x-1.3,0,z),1,DARK,axis=(1,0,0),name='lens_body',radius=5.0*r_,depth=3.4,vertices=64); prim('torus',(x+.4,0,z),1,METAL,axis=(1,0,0),name='lens_ring',major_radius=4.5*r_,minor_radius=.45,major_segments=64); prim('uv_sphere',(x-.3,0,z),3.9*r_,GLASS,(.4,1,1),name='lens',segments=48,ring_count=24)
if DS=='A':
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
if DS=='B':                                                     # ISOGRID: open aerospace-style ribbing, least plastic
    WB=1.6; RIB=1.5
    BP=[((0,0,1),(0,0,30.5)),((0,.633,.774),(0,57.3,9)),((0,1,0),(0,57.3,0)),((0,.875,-.485),(0,57.3,-22)),((0,0,-1),(0,0,-46))]
    bs=shell(lambda X,Y,Z:planes(X,Y,Z,BP,1.),WB); wx=lambda X:X+.0016*X*np.abs(X)
    def bt(d,X,Y,Z):
        A=np.abs(Y); flank=np.maximum(iso(wx(X),Z*1.25,20.,RIB),np.maximum(np.maximum(np.abs(X)-40.5,33-A),np.maximum(Z-27,-22.5-Z)))
        deck=np.maximum(iso(wx(X)+5,Y,17.5,RIB),np.maximum(np.maximum(36-np.abs(X),np.abs(X)-93.5),np.maximum(A-28,26-Z))); return smax(d,-np.minimum(flank,deck),.4)
    def bl(d,X,Y,Z): A=np.abs(Y); return smax(d,-np.maximum(iso(X,Y,20.,RIB),np.maximum(np.maximum(np.abs(X)-92,A-30),np.maximum(Z+42,24-np.abs(X)))),.4)
    two('body',bs,(-99,-60,-49),(99,60,33),bt,bl)
    HP=[((.20,0,.98),(103,0,30.5)),((.22,.6,.77),(103,57.3,9)),((.30,.954,0),(103,57.3,0)),((.25,.82,-.5),(103,57.3,-20)),((.30,0,-.95),(103,0,-45)),((.93,.12,.34),(148,0,0)),((.93,.12,-.34),(148,0,-10))]
    hsol=lambda X,Y,Z:planes(X,Y,Z,HP,1.)
    pod=lambda X,Y,Z:rbox(X,Y,Z,(140,0,-3),(13,25,12),5)
    def hs(X,Y,Z): d=hsol(X,Y,Z); s=np.maximum(np.maximum(d,-(d+WB)),103.-X); return np.maximum(s,-(pod(X,Y,Z)-.4))
    def ht(d,X,Y,Z):
        A=np.abs(Y); m=np.maximum(106.5-X,hsol(X,Y,Z)*0-1); side=np.maximum(iso(X,Z*1.2,15.5,RIB),np.maximum(np.maximum(40-A,X-137),np.maximum(Z-22,-23.5-Z))); up=np.maximum(iso(X+3,Y,14.5,RIB),np.maximum(np.maximum(A-38,X-139),12-Z))
        fr=np.maximum(iso(Y,Z*1.1,14.5,RIB),np.maximum(np.maximum(A-36,141-X),np.maximum(Z-13,-23.5-Z))); return smax(d,-np.maximum(np.minimum(side,up),np.maximum(m,X-128)),.4)
    two('head',hs,(101,-60,-49),(160,60,34),ht,None)
    surf('sensor_pod',lambda X,Y,Z:np.maximum(np.maximum(pod(X,Y,Z),-(pod(X,Y,Z)+1.5)),130-X),(125,-27,-17),(155,27,11),GLASS,.5); surf('sensor_line',lambda X,Y,Z:np.maximum(pod(X,Y,Z)-.35,np.abs(Z+11.2)-.6),(125,-27,-17),(155,27,11),ICE,.4); lens(153.6,-2.)
    RP=[((-.12,0,.99),(-103,0,30.5)),((-.15,.62,.77),(-103,57.3,9)),((-.15,.989,0),(-103,57.3,0)),((-.15,.85,-.5),(-103,57.3,-20)),((-.15,0,-.99),(-103,0,-45)),((-.97,.05,.22),(-131,0,0)),((-.95,.05,-.30),(-131,0,-10))]
    rsol=lambda X,Y,Z:planes(X,Y,Z,RP,1.)
    def rsd(X,Y,Z): d=rsol(X,Y,Z); return np.maximum(np.maximum(d,-(d+WB)),X+103.)
    def rt(d,X,Y,Z):
        A=np.abs(Y); side=np.maximum(iso(X+4,Z*1.2,15.5,RIB),np.maximum(np.maximum(40-A,-123-X),np.maximum(Z-22,-23.5-Z))); up=np.maximum(iso(X,Y,14.5,RIB),np.maximum(np.maximum(A-38,-123-X),18-Z)); bk=np.maximum(iso(Y+4,Z*1.1,17.,RIB),np.maximum(np.maximum(A-41,X+126),np.maximum(Z-17,-23.-Z)))
        return smax(d,-np.maximum(np.minimum.reduce([side,up,bk]),X+106.5),.4)
    two('rear',rsd,(-140,-60,-49),(-101,60,34),rt,None,RED)
if DS=='C':                                                     # CAPSULE: one smooth volume, graded perforation, glass face
    bs=shell(lambda X,Y,Z:rbox(0*X,Y,Z,(0,0,-7.75),(1e3,57.3,38.25),24.))
    def bt(d,X,Y,Z):
        A=np.abs(Y); side=np.maximum(dots(X,Z,6.4,lambda u,v:2.35-.034*np.abs(u-34)-.03*np.abs(v-6)),np.maximum(np.maximum(48-A,np.abs(X)-40),np.maximum(Z-19,-17-Z)))
        up=np.maximum(dots(X,Y,6.4,lambda u,v:2.4-.042*np.abs(np.abs(u)-46)-.03*np.abs(v)),np.maximum(np.maximum(A-27,38-np.abs(X)),np.maximum(np.abs(X)-93,24-Z))); return smax(d,-np.minimum(side,up),.4)
    two('body',bs,(-99,-60,-49),(99,60,33),bt)
    def sup(X,Y,Z,x0,a_,n=2.7): return ((np.abs((X-x0)/a_)**n+np.abs(Y/57.3)**n+np.abs((Z+7.75)/38.25)**n+1e-9)**(1/n)-1)*33
    hsol=lambda X,Y,Z:sup(X,Y,Z,103,53)
    face=lambda X,Y,Z:np.maximum(((np.abs(Y/41)**3.6+np.abs((Z+3)/17.5)**3.6+1e-9)**(1/3.6)-1)*17,112-X)
    def hs(X,Y,Z): d=hsol(X,Y,Z); s=np.maximum(np.maximum(d,-(d+WALL)),103.-X); return smax(s,-(face(X,Y,Z)-1.),.5)
    two('head',hs,(101,-60,-49),(160,60,34),None,None)
    surf('visor',lambda X,Y,Z:np.maximum(np.maximum(hsol(X,Y,Z)+.5,-(hsol(X,Y,Z)+2.)),face(X,Y,Z)),(101,-60,-28),(160,60,20),GLASS,.5)
    surf('halo',lambda X,Y,Z:np.maximum(np.maximum(hsol(X,Y,Z)+.25,-(hsol(X,Y,Z)+1.8)),np.abs(face(X,Y,Z)+1.9)-.55),(101,-60,-28),(160,60,20),ICE,.4); lens(155.6,-3.,1.15)
    rsol=lambda X,Y,Z:sup(X,Y,Z,-103,31)
    def rsd(X,Y,Z): d=rsol(X,Y,Z); return np.maximum(np.maximum(d,-(d+WALL)),X+103.)
    def rt(d,X,Y,Z): return smax(d,-np.maximum(dots(Y,Z,6.4,lambda u,v:2.5-.05*np.hypot(u,(v-4)*1.5)),X+120),.4)
    two('rear',rsd,(-140,-60,-49),(-101,60,34),rt,None,RED)
if DS=='D':                                                     # FIELD: ribbed panels, bumpers, side rails
    BP=[((0,0,1),(0,0,30.5)),((0,.60,.80),(0,57.3,12)),((0,1,0),(0,57.3,0)),((0,.875,-.485),(0,57.3,-22)),((0,0,-1),(0,0,-46))]
    def bsol(X,Y,Z):
        return planes(X,Y,Z,BP,2.)
    bs=shell(bsol,1.6)
    def bt(d,X,Y,Z):
        A=np.abs(Y); side=np.minimum.reduce([bar(Z,X,-8+5.6*i,0,2.4,74-13*i,0.) for i in range(3)]); up=np.minimum.reduce([bar(X,A,sg*(48+9*i),14,3.2,15-2*i,0.) for sg in(1,-1) for i in range(5)])
        return smax(d,-np.minimum(np.maximum(side,48-A),np.maximum(up,24-Z)),.5)
    two('body',bs,(-99,-60,-49),(99,60,33),bt)
    rail=lambda X,Y,Z:smin(smin(cone(X,np.abs(Y),Z,(-74,37,42),(74,37,42),3.,3.),np.minimum(cone(X,np.abs(Y),Z,(-74,37,42),(-88,28,31),3.,3.8),cone(X,np.abs(Y),Z,(74,37,42),(88,28,31),3.,3.8)),2),np.minimum(cone(X,np.abs(Y),Z,(30,37,42),(30,34,28.6),2.6,3.4),cone(X,np.abs(Y),Z,(-30,37,42),(-30,34,28.6),2.6,3.4)),3)
    surf('rails',lambda X,Y,Z:np.maximum(np.maximum(rail(X,Y,Z),-(rail(X,Y,Z)+1.5)),-(bsol(X,Y,Z)+.2)),(-95,-42,24),(95,42,47),DARK)
    HP=[((.16,0,.987),(103,0,30.5)),((.22,.58,.78),(103,57.3,12)),((.22,.975,0),(103,57.3,0)),((.2,.84,-.5),(103,57.3,-20)),((.26,0,-.965),(103,0,-45)),((.90,.10,.42),(150,0,2)),((.95,.10,-.28),(150,0,-6))]
    hsol=lambda X,Y,Z:planes(X,Y,Z,HP,2.5)
    rec=lambda X,Y,Z:np.maximum(rbox(0*X,Y,Z,(0,0,-1),(1e3,40,10.5),4),130-X)
    def hs(X,Y,Z): d=hsol(X,Y,Z); s=np.maximum(np.maximum(d,-(d+1.6)),103.-X); return smax(s,-rec(X,Y,Z),.5)
    def ht(d,X,Y,Z): A=np.abs(Y); return cuts(d,[bar(X,A,113+7*i,15,3.,20-3*i,0.) for i in range(3)],14-Z)
    two('head',hs,(101,-60,-49),(162,60,34),ht)
    surf('visor',lambda X,Y,Z:np.maximum(np.maximum(hsol(X,Y,Z)+4.5,-(hsol(X,Y,Z)+6.)),rec(X,Y,Z)-.8),(101,-60,-28),(162,60,20),DARK,.5)
    def bump(X,Y,Z,x0,sg):
        A=np.abs(Y); q=cone(sg*X,A,Z,(x0,0,-20),(x0-3,38,-20),6.4,6.4); q=smin(q,cone(sg*X,A,Z,(x0-3,38,-20),(x0-26,56,-20),6.4,5.),3); return q
    fb=lambda X,Y,Z:bump(X,Y,Z,149,1); rb=lambda X,Y,Z:bump(X,Y,Z,130,-1)
    surf('bumper_front',lambda X,Y,Z:np.maximum(np.maximum(fb(X,Y,Z),-(fb(X,Y,Z)+1.5)),-(hsol(X,Y,Z)+1.)),(103,-64,-30),(158,64,-10),DARK);
    for sg in(1,-1):
        prim('cylinder',(143.6,sg*25,-1),1,METAL,axis=(1,0,0),name='lamp',radius=8.,depth=5,vertices=64); prim('cylinder',(146.3,sg*25,-1),1,ICE,axis=(1,0,0),name='lamp_led',radius=6.4,depth=.8,vertices=64)
    lens(146.2,-1.,1.35)
    RP=[((-.1,0,.995),(-103,0,30.5)),((-.12,.6,.79),(-103,57.3,12)),((-.12,.993,0),(-103,57.3,0)),((-.12,.86,-.5),(-103,57.3,-20)),((-.15,0,-.99),(-103,0,-45)),((-.97,.05,.22),(-131,0,0)),((-.95,.05,-.30),(-131,0,-10))]
    rsol=lambda X,Y,Z:planes(X,Y,Z,RP,2.5)
    def rsd(X,Y,Z): d=rsol(X,Y,Z); return np.maximum(np.maximum(d,-(d+1.6)),X+103.)
    def rt(d,X,Y,Z): A=np.abs(Y); return cuts(d,[bar(Y,Z,-27+9*i,4,3.4,22-2.5*abs(i-3),0.) for i in range(7)],X+120)
    two('rear',rsd,(-140,-60,-49),(-101,60,34),rt,None,RED)
    surf('bumper_rear',lambda X,Y,Z:np.maximum(np.maximum(rb(X,Y,Z),-(rb(X,Y,Z)+1.5)),-(rsol(X,Y,Z)+1.)),(-140,-64,-30),(-101,64,-10),DARK)
def label(t,x,z,size,mt,y=57.45):
    for sg in(1,-1):
        cu=bpy.data.curves.new('label','FONT'); cu.body=t; cu.size=size*S*1.38; cu.align_x='CENTER'; cu.align_y='CENTER'; cu.extrude=.15*S; cu.offset=.0012; cu.materials.append(mt); o=bpy.data.objects.new('label',cu); sc.collection.objects.link(o)
        o.matrix_world=Matrix(((-sg,0,0,x*S),(0,0,sg,sg*y*S),(0,1,0,z*S),(0,0,0,1)))
if DS in 'EFG':
    PR=(lambda X,Z:0)
    def vents(d,X,Y,Z):                                          # one dark strip along the spine, louvred
        A=np.abs(Y); L=[bar(X,Y,sg*(42+6.2*i),0,3.4,20,0.) for sg in(1,-1) for i in range(8)]; return smax(d,-np.maximum(np.minimum.reduce(L),24-Z),.4)
    def ports(d,X,Y,Z): return smax(d,-np.maximum(np.minimum(rbox(X,0*Y,Z,(-32,0,-6),(4.5,1e3,4.5),1.4),rbox(X,0*Y,Z,(-31,0,-6),(0.1,1e3,.1),.05)),48-np.abs(Y)),.4)
if DS=='E':                                                     # STRIDE: soft continuous volumes, small sensor face
    BP=[((0,0,1),(0,0,31)),((0,.62,.785),(0,57.3,11.5)),((0,1,0),(0,57.3,0)),((0,.80,-.60),(0,57.3,-26)),((0,0,-1),(0,0,-46))]
    bs=shell(lambda X,Y,Z:planes(X,Y,Z,BP,3.6))
    surf('body',lambda X,Y,Z:ports(vents(bs(X,Y,Z),X,Y,Z),X,Y,Z),(-99,-60,-49),(99,60,34),LIGHT); label('CHAMA9MA9',12,-6,6.4,mat('ink',(.85,.86,.87),.5))
    hsol=lambda X,Y,Z:planes(X,Y,Z,[((.25,0,.968),(103,0,31)),((.36,.55,.755),(103,57.3,8)),((.50,.866,0),(103,57.3,0)),((.42,.70,-.58),(103,57.3,-24)),((.27,0,-.963),(103,0,-46)),((1,0,.06),(153,0,0))],7.)
    face=lambda X,Y,Z:np.maximum(((np.abs(Y/16)**3.2+np.abs((Z+4)/17.5)**3.2+1e-9)**(1/3.2)-1)*17,138-X)
    def hs(X,Y,Z): d=hsol(X,Y,Z); q=np.maximum(np.maximum(d,-(d+WALL)),103.-X); q=smax(q,-(face(X,Y,Z)-.7),.5); return smax(q,-np.maximum(np.minimum.reduce([bar(X,Z,112+5.5*i,4,2.4,20-2*i,-.35) for i in range(4)]),40-np.abs(Y)),.4)
    surf('head',hs,(101,-60,-49),(160,60,34),LIGHT)
    surf('visor',lambda X,Y,Z:np.maximum(np.maximum(hsol(X,Y,Z)+.6,-(hsol(X,Y,Z)+2.1)),face(X,Y,Z)),(130,-24,-30),(160,24,22),GLASS,.5); lens(151.6,4.,1.); lens(152.4,-10.,.62)
    for sg in(1,-1): surf('light%d'%sg,lambda X,Y,Z:np.maximum(np.maximum(hsol(X,Y,Z)-.25,-(hsol(X,Y,Z)+1.3)),np.maximum(rbox(0*X,Y,Z,(0,sg*20.6,-4),(1e3,1.,10),1.),140-X)),(135,-28,-20),(160,28,14),ICE,.4)
    rsol=lambda X,Y,Z:planes(X,Y,Z,[((-.12,0,.99),(-103,0,31)),((-.14,.61,.78),(-103,57.3,8)),((-.22,.975,0),(-103,57.3,0)),((-.2,.79,-.58),(-103,57.3,-24)),((-.3,0,-.954),(-103,0,-46)),((-1,0,.08),(-131,0,0))],8.)
    def rsd(X,Y,Z): d=rsol(X,Y,Z); q=np.maximum(np.maximum(d,-(d+WALL)),X+103.); return smax(q,-np.maximum(np.minimum.reduce([bar(Z,Y,-8+5.6*i,0,2.8,46-4*i,0.) for i in range(4)]),X+118),.4)
    surf('rear',rsd,(-140,-60,-49),(-101,60,34),LIGHT); surf('rear_light',lambda X,Y,Z:np.maximum(np.maximum(rsol(X,Y,Z)-.2,-(rsol(X,Y,Z)+1.3)),np.maximum(rbox(0*X,Y,Z,(0,0,-18),(1e3,26,1.1),1.),X+120)),(-140,-30,-22),(-115,30,-14),RED,.4)
if DS=='F':                                                     # RANGER: long flat body, square sensor head
    BP=[((0,0,1),(0,0,31)),((0,.707,.707),(0,57.3,16)),((0,1,0),(0,57.3,0)),((0,.80,-.60),(0,57.3,-28)),((0,0,-1),(0,0,-46))]
    bs=shell(lambda X,Y,Z:planes(X,Y,Z,BP,3.))
    surf('body',lambda X,Y,Z:smax(ports(vents(bs(X,Y,Z),X,Y,Z),X,Y,Z),-(Z+27),.4),(-99,-60,-49),(99,60,34),LIGHT); surf('belly',lambda X,Y,Z:smax(bs(X,Y,Z),Z+28.4,.4),(-99,-60,-49),(99,60,-24),DARK); label('CHAMA9MA9',12,-6,6.4,mat('ink',(.012,.012,.013),.5))
    hsol=lambda X,Y,Z:planes(X,Y,Z,[((.04,0,.999),(103,0,31)),((.05,.706,.706),(103,57.3,16)),((.10,.995,0),(103,57.3,0)),((.10,.796,-.597),(103,57.3,-28)),((.10,0,-.995),(103,0,-46)),((.985,0,.17),(152,0,-8))],3.5)
    face=lambda X,Y,Z:np.maximum(rbox(0*X,Y,Z,(0,0,-8),(1e3,31,25),7),136-X)
    def hs(X,Y,Z): d=hsol(X,Y,Z); q=np.maximum(np.maximum(d,-(d+WALL)),103.-X); return smax(q,-(face(X,Y,Z)-.7),.5)
    surf('head',hs,(101,-60,-49),(162,60,34),LIGHT)
    def fp(X,Y,Z): d=hsol(X,Y,Z)+2.2; q=np.maximum(np.maximum(d,-(d+1.5)),face(X,Y,Z)); return smax(q,-np.maximum(np.minimum.reduce([bar(Z,Y,-15-5*i,0,2.4,30-4*i,0.) for i in range(4)]),-(hsol(X,Y,Z)+3.1)),.3)
    surf('face_panel',fp,(130,-36,-38),(162,36,22),DARK,.5); zf=7.; xf=152-.1726*(zf+8)-1.6; lens(xf,zf,1.35)
    for sg in(1,-1):
        prim('cylinder',(xf-.4,sg*13.5,zf),1,METAL,axis=(1,0,.17),name='eye_ring',radius=4.2,depth=1.6,vertices=48); prim('cylinder',(xf,sg*13.5,zf),1,GLASS,axis=(1,0,.17),name='eye',radius=3.4,depth=1.8,vertices=48)
        surf('light%d'%sg,lambda X,Y,Z:np.maximum(np.maximum(hsol(X,Y,Z)+1.2,-(hsol(X,Y,Z)+3.)),np.maximum(rbox(0*X,Y,Z,(0,sg*25.6,-8),(1e3,1.2,16),1.),140-X)),(135,-30,-28),(162,30,12),ICE,.4)
    rsol=lambda X,Y,Z:planes(X,Y,Z,[((-.04,0,.999),(-103,0,31)),((-.05,.706,.706),(-103,57.3,16)),((-.10,.995,0),(-103,57.3,0)),((-.10,.796,-.597),(-103,57.3,-28)),((-.10,0,-.995),(-103,0,-46)),((-1,0,.12),(-130,0,0))],3.5)
    def rsd(X,Y,Z): d=rsol(X,Y,Z); q=np.maximum(np.maximum(d,-(d+WALL)),X+103.); return smax(q,-np.maximum(np.minimum.reduce([bar(Z,Y,-20+6.*i,0,3.,56-3*i,0.) for i in range(5)]),X+118),.4)
    surf('rear',rsd,(-140,-60,-49),(-101,60,34),LIGHT); surf('rear_light',lambda X,Y,Z:np.maximum(np.maximum(rsol(X,Y,Z)-.2,-(rsol(X,Y,Z)+1.3)),np.maximum(rbox(0*X,Y,Z,(0,0,-27),(1e3,22,1.1),1.),X+118)),(-140,-26,-31),(-115,26,-23),RED,.4)
if DS=='G':                                                     # FORGE: built like the arm: dog-bone links, slots, black joints
    BP=[((0,0,1),(0,0,31)),((0,.62,.785),(0,57.3,9)),((0,1,0),(0,57.3,0)),((0,.80,-.60),(0,57.3,-24)),((0,0,-1),(0,0,-46))]
    bs=shell(lambda X,Y,Z:planes(X,Y,Z,BP,3.)); lo_=lambda X:-19+0*X
    def flank(d,X,Y,Z): return smax(d,-np.maximum(np.minimum.reduce([np.hypot(np.maximum(np.abs(X-x0)-hl,0),Z-z0)-3.3 for x0,hl,z0 in((-22,9,3.5),(14,16,3.5),(-14,16,-7.5),(24,7,-7.5))]),47-np.abs(Y)),.6)
    surf('body',lambda X,Y,Z:smax(flank(vents(bs(X,Y,Z),X,Y,Z),X,Y,Z),lo_(X)+.7-Z,.4),(-99,-60,-49),(99,60,34),LIGHT); surf('belly',lambda X,Y,Z:smax(bs(X,Y,Z),Z-lo_(X)+.7,.4),(-99,-60,-49),(99,60,-14),DARK)
    HP=[((.30,0,.954),(103,0,31)),((.36,.60,.715),(103,57.3,9)),((.40,.917,0),(103,57.3,0)),((.36,.68,-.64),(103,57.3,-24)),((.26,0,-.966),(103,0,-46)),((1,0,.05),(150,0,0))]
    hsol=lambda X,Y,Z:planes(X,Y,Z,HP,2.5); octo=lambda Y,Z,R:np.maximum(np.maximum(np.abs(Y)*.86,np.abs(Z+7)),(np.abs(Y)*.86+np.abs(Z+7))*.7071)-R
    seam=lambda X,Y,Z:X-131-.0*Z
    def hs(X,Y,Z): d=hsol(X,Y,Z); q=np.maximum(np.maximum(d,-(d+WALL)),103.-X); return smax(q,-np.maximum(octo(Y,Z,18.5),140-X),.6)
    def brow(X,Y,Z): return smax(smax(hs(X,Y,Z),seam(X,Y,Z)+.6,.4),-np.maximum(np.minimum.reduce([np.hypot(np.maximum(np.abs(X-116)-6.5,0),Z-z0)-2.2 for z0 in(2,-7,-16)]),40-np.abs(Y)),.4)
    surf('head',brow,(101,-60,-49),(160,60,34),LIGHT); surf('nose',lambda X,Y,Z:smax(hs(X,Y,Z),.6-seam(X,Y,Z),.4),(120,-50,-49),(160,50,34),DARK)
    surf('visor',lambda X,Y,Z:np.maximum(np.maximum(hsol(X,Y,Z)+1.4,-(hsol(X,Y,Z)+3.)),octo(Y,Z,17.9)),(130,-28,-30),(160,28,16),GLASS,.5); surf('light1',lambda X,Y,Z:np.maximum(np.maximum(hsol(X,Y,Z)+.9,-(hsol(X,Y,Z)+2.6)),np.abs(octo(Y,Z,16.2))-.55),(130,-28,-30),(160,28,16),ICE,.4); lens(149.4,-7.,1.3)
    rsol=lambda X,Y,Z:planes(X,Y,Z,[((-.14,0,.99),(-103,0,31)),((-.18,.61,.77),(-103,57.3,9)),((-.2,.98,0),(-103,57.3,0)),((-.18,.79,-.585),(-103,57.3,-24)),((-.2,0,-.98),(-103,0,-46)),((-1,0,.10),(-130,0,0))],3.)
    def rsd(X,Y,Z): d=rsol(X,Y,Z); q=np.maximum(np.maximum(d,-(d+WALL)),X+103.); return smax(q,-np.maximum(np.minimum.reduce([np.hypot(np.maximum(np.abs(Y)-hl,0),Z-z0)-2.4 for hl,z0 in((24,14),(29,5.5),(24,-3))]),X+118),.4)
    surf('rear',lambda X,Y,Z:smax(rsd(X,Y,Z),lo_(X)+.7-Z,.4),(-140,-60,-49),(-101,60,34),LIGHT); surf('rear_low',lambda X,Y,Z:smax(rsd(X,Y,Z),Z-lo_(X)+.7,.4),(-140,-60,-49),(-101,60,-14),DARK); surf('rear_light',lambda X,Y,Z:np.maximum(np.maximum(rsol(X,Y,Z)-.2,-(rsol(X,Y,Z)+1.3)),np.maximum(rbox(0*X,Y,Z,(0,0,-14),(1e3,24,1.1),1.),X+118)),(-140,-28,-18),(-115,28,-10),RED,.4)
# RPLIDAR C1 stand-in (about 56 x 56 x 41 mm) on a flat deck
if LID:
    surf('lidar_ring',lambda X,Y,Z:np.maximum(np.maximum(rbox(X,Y,0*Z,(0,0,0),(31.5,31.5,1e3),13),-rbox(X,Y,0*Z,(0,0,0),(28.6,28.6,1e3),11)),np.abs(Z-31.6)-1.6),(-34,-34,28),(34,34,35),ACC)
    surf('lidar_base',lambda X,Y,Z:rbox(X,Y,Z,(0,0,40),(27.8,27.8,9.5),6),(-30,-30,29),(30,30,51),DARK)
    cyl_=lambda X,Y,Z,r,a,b:np.maximum(np.sqrt(X*X+Y*Y)-r,np.maximum(a-Z,Z-b))
    surf('lidar_glass',lambda X,Y,Z:cyl_(X,Y,Z,24.4,49,66),(-28,-28,47),(28,28,68),GLASS); surf('lidar_cap',lambda X,Y,Z:smax(np.sqrt(X*X+Y*Y)-25.6,np.maximum(65-Z,Z-71.5),2),(-28,-28,63),(28,28,73),DARK)
if DS in 'EFG':                                                 # four-armed saddle: same star foot as the arm, bolts down on the deck
    def star(X,Y,Z,rt,rw,c0):
        A,B=np.abs(X),np.abs(Y); t=np.clip((A+B)/2/rt,0,1); arm=np.hypot(A-t*rt,B-t*rt)-(rw+4*(1-t)); return smin(smin(arm,np.hypot(X,Y)-c0,14),np.hypot(A-rt,B-rt)-rw-1.5,3)
    def saddle(X,Y,Z):
        d=smax(star(X,Y,Z,43.,6.5,34.),np.maximum(30.6-Z,Z-36.6),1.4); d=np.maximum(d,-np.maximum(star(X,Y,Z,43.,4.7,32.2),Z-34.6))     # thin top, open underneath
        d=np.maximum(d,-np.hypot(np.abs(X)-43,np.abs(Y)-43)+2.1); d=np.maximum(d,-(np.hypot(X,Y)-13)); post=np.maximum(np.hypot(np.abs(X)-43,np.abs(Y)-43)-5.,np.maximum(30.6-Z,Z-36)); d=np.minimum(d,np.maximum(post,-(np.hypot(np.abs(X)-43,np.abs(Y)-43)-2.1))); web=np.maximum(np.maximum(rbox(X,Y,0*Z,(0,0,0),(30,26,1e3),4),-rbox(X,Y,0*Z,(0,0,0),(28,24,1e3),3)),np.maximum(30.6-Z,Z-35)); return np.minimum(d,web)
    surf('arm_saddle',saddle,(-56,-56,30),(56,56,38),JOINT,.5)
    NA=[prim('cylinder',(sx_*43,sy_*43,37.),1,METAL,name='bolt',radius=3.6,depth=2.,vertices=6) for sx_ in(1,-1) for sy_ in(1,-1)]
    NA.append(surf('saddle_cap',lambda X,Y,Z:smax(np.hypot(X,Y)-24,np.maximum(36.5-Z,Z-38.6),1.),(-27,-27,35),(27,27,40),LINK,.5)); BOLT=NA[:4]
    # ---- stand-in for the arm, sized from the photos against its MG996R servos (not measured)
    n0=set(sc.objects); ZB=37.
    def acyl(X,Y,Z,r0,r1,z0,z1,k=1.): return smax(np.hypot(X,Y)-(r0+(r1-r0)*np.clip((Z-z0)/(z1-z0),0,1)),np.maximum(z0-Z,Z-z1),k)
    def abase(X,Y,Z):
        q=np.clip((Z-ZB)/34,0,1); flare=np.hypot(X,Y)-(31+15*(1-q)**2.2); A,B=np.abs(X),np.abs(Y); fin=np.maximum(np.abs(A-B)*.7071-(5+3*(1-q)),(A+B)*.7071-(33+28*(1-q)**1.9)); foot=smax(np.hypot(A-43,B-43)-8,Z-ZB-5,1.5)
        d=smax(smin(smin(flare,fin,7),foot,4),np.maximum(ZB+.2-Z,Z-ZB-34),1.2); return np.maximum(d,-np.maximum(np.hypot(A-43,B-43)-2.4,ZB+3-Z))
    surf('arm_base',abase,(-58,-58,34),(58,58,76),JOINT,.6)
    ZS=ZB+34+30
    def turret(X,Y,Z):
        d=acyl(X,Y,Z,30,29,ZB+34.8,ZB+44,1.5); ears=smax(np.maximum(np.hypot(X,np.maximum(ZS-Z,0)*.55+np.maximum(Z-ZS,0))-19,ZB+38-Z),np.abs(np.abs(Y)-19.5)-3.6,1.2); return smin(d,ears,4)
    surf('arm_turret',turret,(-34,-34,68),(34,34,124),JOINT,.6)
    def link(P,ang): return Matrix.Translation(Vector(P)*S)@Matrix.Rotation(ang,4,'Y')          # local +Z runs along the link
    t1,t2,t3=math.radians(-24),math.radians(74),math.radians(112); L1,L2=112.,112.
    P1=(0,0,ZS); P2=(L1*math.sin(t1),0,ZS+L1*math.cos(t1)); P3=(P2[0]+L2*math.sin(t2),0,P2[2]+L2*math.cos(t2)); P4=(P3[0]+44*math.sin(t3),0,P3[2]+44*math.cos(t3))
    def lower(X,Y,Z):                                            # twin plates with a long slot
        w=17.5-6*np.sin(np.pi*np.clip(Z/L1,0,1)); o=smin(np.hypot(X,Z)-18,smin(np.hypot(X,Z-L1)-15,np.maximum(np.abs(X-3*np.sin(np.pi*np.clip(Z/L1,0,1)))-w+2,np.abs(Z-L1/2)-L1/2),5),5)
        pl=smax(o,np.abs(np.abs(Y)-11.5)-3.,1.2); web=np.maximum(np.maximum(o+3,np.abs(Y)-11.5),np.abs(Z-L1/2-3)-22); sl=np.hypot(X-3,np.maximum(np.abs(Z-L1/2-3)-22,0))-4.2; return np.maximum(np.minimum(pl,web),-sl)
    surf('arm_lower',lower,(-24,-18,-22),(24,18,L1+20),LINK,.6,link(P1,t1))
    surf('arm_elbow',lambda X,Y,Z:smin(smax(np.hypot(X,Z)-13,np.abs(Y)-20,1.5),smax(np.sqrt(X**2+Y**2)-np.where(Z<-6,21-.022*(Z+6)**2,21.),np.maximum(-34-Z,Z-19),2.),6),(-26,-26,-38),(26,26,22),JOINT,.6,link(P2,t2))
    def fore(X,Y,Z):
        t=np.clip((Z-20)/(L2-34),0,1); tube=smax(np.hypot(X,Y)-(20.5-7*t),np.maximum(20-Z,Z-(L2-10)),1.); disc=smax(np.hypot(X,Z-L2)-17,np.abs(np.abs(Y)-15)-2.6,1.2); d=smin(tube,disc,9); d=np.maximum(d,-np.maximum(np.hypot(X,Z-L2)-18.5,np.abs(Y)-12.2)); slot=np.maximum(np.hypot(Y,np.maximum(np.abs(Z-54)-9,0))-5.,8-np.abs(X)); return smax(d,-np.maximum(slot,16-np.hypot(X,Y)*1.-0),.5)
    surf('arm_fore',fore,(-25,-25,17),(25,25,L2+20),LINK,.6,link(P2,t2))
    surf('arm_wrist',lambda X,Y,Z:smin(smax(np.hypot(X,Z)-13,np.abs(Y)-11.6,1.5),acyl(X,Y,Z,15.5,14.5,8,40,1.5),4),(-20,-20,-16),(20,20,43),JOINT,.6,link(P3,t3))
    def palm(X,Y,Z): o=np.maximum(np.maximum(np.abs(Y)-21,np.abs(Z-14)-15),(np.abs(Y)+np.abs(Z-14))*.7071-19.5); return smax(o,np.abs(X)-7.5,1.2)
    surf('arm_palm',palm,(-10,-24,-4),(10,24,32),LINK,.5,link(P4,t3))
    def finger(X,Y,Z): B=np.abs(Y); d=np.minimum(np.minimum(cone(X,B,Z,(0,11,24),(0,27,42),4.6,4.2),cone(X,B,Z,(0,27,42),(0,15,80),4.8,3.4)),cone(X,B,Z,(0,4,30),(0,21,50),2.4,2.4)); return smax(np.maximum(d,-1e3),np.abs(X)-4.2,1.)
    surf('arm_fingers',finger,(-7,-36,16),(7,36,88),DARK,.5,link(P4,t3))
    def sbox(M,c,sz): surf('arm_servo%d'%len(sc.objects),lambda X,Y,Z:smin(rbox(X,Y,Z,c,sz,1.2),rbox(X,Y,Z,(c[0],c[1],c[2]),(sz[0]*.98,sz[1]*.12,sz[2]*1.33),.8),.3),tuple(c[i]-sz[i]*1.5-2 for i in range(3)),tuple(c[i]+sz[i]*1.5+2 for i in range(3)),SERVO,.6,M)
    sbox(link(P1,math.radians(118)),(0,-41,7),(9.9,18.5,20.3)); sbox(link(P2,t1),(0,-37,-9),(9.9,18.5,20.3))
    for nm_,P_,y0_,y1_ in(('arm_col1',P1,-27,-14),('arm_col2',P2,-24,-10)): surf(nm_,lambda X,Y,Z:smax(np.hypot(X,Z)-13.,np.maximum(y0_-Y,Y-y1_),1.),(-16,y0_-3,-16),(16,y1_+3,16),JOINT,.6,link(P_,0)); sbox(link(P4,t3),(-13.5,0,12),(8.,6.2,11.5)); sbox(link(P3,t3),(-13.,0,20),(8.,6.2,11.5))
    ARMOBJ=[o for o in sc.objects if o not in n0]
# ------------------------------------------------------------------ battery tray under the belly, for a 105 x 34 x 24 mm pack
TR={'A':4,'B':3,'C':11,'D':6,'E':10,'F':5,'G':5}[DS]; tsol=lambda X,Y,Z:rbox(X,Y,Z,(0,0,-52),(56.2,19.6,23.5),TR)
def trayf(X,Y,Z):
    d=tsol(X,Y,Z); s=np.maximum(np.maximum(d,-(d+1.5)),Z+46.2); A=np.abs(Y)
    c={'A':lambda:np.minimum.reduce([bar(X,Z,-40+13*i,-60,2.4+.3*i,14,-.5) for i in range(7)]),'B':lambda:np.maximum(iso(X,Z+3,14.5,1.7),np.maximum(np.abs(X)-52,np.abs(Z+60)-11)),'C':lambda:np.maximum(dots(X,Z+60,6.4,lambda u,v:2.3-.03*np.abs(u)),np.abs(Z+60)-9),'D':lambda:np.minimum.reduce([bar(Z,X,-54-6*i,0,2.4,86,0.) for i in range(3)])}; c['E']=c['F']=c['G']=lambda:np.minimum.reduce([bar(X,Z,-42+12*i,-60,3.,15,0.) for i in range(8)]); c=c[DS]()
    return smax(s,-np.maximum(c,15-A),.4)
surf('battery_tray',trayf,(-58,-22,-77),(58,22,-44),DARK)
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
        p=P(X,Z) if callable(P) else poly(X,Z,P); o=smax(smax(p,Y-y1-.03*(Z+30),1.),(p+(Y-y1)*ch)/math.hypot(1,ch)+3.,1.); return np.maximum(np.maximum(o,-(o+1.6)),47.-Y),p
    return f
FCAP=cap(FP,59.5,1.0); QCAP=cap(QP,62.,1.3); FPF=lambda X,Z:poly(X,Z,FP); QPF=lambda X,Z:poly(X,Z,QP)
def carrier(P): return lambda X,Y,Z:np.maximum(CS,-np.maximum(P(X,Z)+3.2,44.-Y))   # original cover, opened under the new panel
def fpanel(X,Y,Z):
    d,p=FCAP(X,Y,Z); L=[bar(Z,X,8-8.6*i,5+1.1*i,2.2+.32*i,19-1.0*i,.55) for i in range(7)]; return cuts(d,L,np.maximum(p+5.2,54-Y))
def qpanel(X,Y,Z):                                            # open truss: three different triangles left by two diagonal ribs
    d,p=QCAP(X,Y,Z); r1=np.abs((X-4)*.80+(Z+6)*.60)-2.3; r2=np.abs((X-12)*.88-(Z+34)*.47)-2.3
    return smax(d,-np.maximum(smax(p+7.,-np.minimum(r1,r2),1.5),50-Y),.4)
def cap2(ax_,az_,ra,bx_,bz_,rb):                             # rounded limb-shaped outline
    d_=np.array([bx_-ax_,bz_-az_],float)
    def f(X,Z): t=np.clip(((X-ax_)*d_[0]+(Z-az_)*d_[1])/(d_@d_),0,1); return np.hypot(X-ax_-t*d_[0],Z-az_-t*d_[1])-(ra+(rb-ra)*t)
    return f
if DS=='B':
    FP=[(-15,-4),(-9,20),(19,20),(23,8),(23,-52),(14,-66),(3,-66)]; QP=[(-20,-14),(-14,20),(20,20),(29,2),(27,-46),(18,-66),(4,-66)]; FPF=lambda X,Z:poly(X,Z,FP); QPF=lambda X,Z:poly(X,Z,QP); FCAP=cap(FP,58.6,1.); QCAP=cap(QP,59.5,1.)
    def fpanel(X,Y,Z): d,p=FCAP(X,Y,Z); return smax(d,-np.maximum(np.maximum(iso(Z+5,X-3,13.5,1.6),p+3.6),50-Y),.4)
    def qpanel(X,Y,Z): d,p=QCAP(X,Y,Z); return smax(d,-np.maximum(np.maximum(iso(Z*1.0+2,X-4,18.5,1.8),p+3.8),50-Y),.4)
if DS=='C':
    FPF=cap2(3,1,17.5,12,-55,11); QPF=cap2(4,-2,24,13,-54,12); FCAP=cap(FPF,59.5,.8); QCAP=cap(QPF,61.5,.8)
    def fpanel(X,Y,Z): d,p=FCAP(X,Y,Z); return smax(d,-np.maximum(np.maximum(dots(Z,X-6,6.4,lambda u,v:2.5+.030*u),p+5),52-Y),.4)
    def qpanel(X,Y,Z): d,p=QCAP(X,Y,Z); g=np.hypot(X-4,Z+2); return smax(d,-np.maximum(np.abs(g-14.5)-1.1,np.maximum(52-Y,-np.maximum(np.abs(X-4)-3.,0*X-1))),.4)
if DS=='D':
    FP=[(-15,2),(-11,20),(20,20),(24,14),(24,-50),(17,-66),(1,-66)]; QP=[(-25,2),(-19,20),(25,20),(32,8),(32,-34),(20,-66),(1,-66),(-16,-40)]; FPF=lambda X,Z:poly(X,Z,FP); QPF=lambda X,Z:poly(X,Z,QP); FCAP=cap(FP,59.5,1.4); QCAP=cap(QP,61.5,1.4)
    def fpanel(X,Y,Z): d,p=FCAP(X,Y,Z); return cuts(d,[bar(Z,X,6-10*i,5+1.2*i,3.2,18-1.2*i,0.) for i in range(3)],np.maximum(p+5,53-Y))
    def qpanel(X,Y,Z): d,p=QCAP(X,Y,Z); return cuts(d,[bar(X,Z,-6+9.5*i,-9-4*i,3.4,30-5*i,0.) for i in range(4)],np.maximum(p+6,53-Y))
if DS in 'EFG':                                                  # round hip, thigh and slim lower leg as continuous shells
    LS=meshsdf(LIMB,lo,shp,h); SS=meshsdf(Lg['thigh_servo'][0],lo,shp,h)
    slo=(-24,-30,-116); shi=(26,32,24); sx=[np.arange(slo[i],shi[i]+h,h,dtype=np.float32) for i in range(3)]; ssh=tuple(len(v) for v in sx)
    WS=meshsdf(Lg['shin'][0],slo,ssh,h); FS=meshsdf(Lg['foot'][0],slo,ssh,h); MS=meshsdf(Lg['shin_servo'][0],slo,ssh,h)
    def newshin(X,Y,Z):                                          # motor seat, foot mount and length stay; only the middle is reshaped
        tz=np.clip((-30-Z)/66,0,1); cx=-1.5+9.5*np.sin(np.pi*np.clip(tz*.95,0,1))**1.0*(1-.35*tz); rx=11.2-4.4*np.sin(np.pi*tz*.5)**.8*(1-.0*tz)+7.2*sstep(.72,1.02,tz); ry=9.2-2.6*np.maximum(np.sin(np.pi*tz),0)**.8
        t=(np.sqrt(((X-cx)/rx)**2+(Y/ry)**2)-1)*np.minimum(rx,ry); t=smax(t,np.maximum(Z+37,-99-Z),2.); t=np.maximum(t,-(np.minimum(MS,FS)-.35)); keep_=np.maximum(WS,-np.maximum(Z+43,-97.-Z)); return smin(keep_,t,3.)
    PSH=surf('new_shin',newshin,slo,shi,LIGHT,h).data; NS=GR['new_shin'][0]; bpy.data.objects.remove(bpy.data.objects['new_shin'])
    ALL=np.minimum(np.minimum(NS,FS),MS)
    def swept(X,Y,Z):                                            # room the lower leg needs through its whole knee travel
        o=np.full(X.shape,3.,np.float32)
        for t in np.linspace(-2.27,.35,22):
            c_,s_=math.cos(t),math.sin(t); x,z=X-KN[0],Z-KN[2]; q=(c_*x-s_*z,Y-KN[1],s_*x+c_*z); ix=[np.round((q[i]-slo[i])/h).astype(np.int32) for i in range(3)]; ok=np.logical_and.reduce([(ix[i]>=0)&(ix[i]<ssh[i]) for i in range(3)]); v=np.full(X.shape,3.,np.float32); v[ok]=ALL[ix[0][ok],ix[1][ok],ix[2][ok]]; o=np.minimum(o,v)
        return o
    LEGC=lambda X,Z:cap2(2,-8,19,11.3,-80,14.5)(X,Z) if DS!='G' else smin(np.hypot(X-11.3,Z+80)-14.8,cap2(3,-8,13.5,10.5,-76,11.5)(X,Z),6.)
    def legsolid(X,Y,Z):
        g_=np.hypot(X-1.5,Z+1); ch=10. if DS=='E' else 5.
        pod=smax(g_-26.5,np.maximum(Y-59.5,15.-Y),ch); th=smax(LEGC(X,Z),np.maximum(Y-(57.2+.0*Z),17.-Y),11. if DS=='E' else 5.); d=smin(pod,th,9.)
        if DS=='F': d=smax(d,-np.maximum(g_-17.5,58.-Y),.8)       # stepped cap
        return d
    def thighshell(X,Y,Z):
        d=legsolid(X,Y,Z); q=np.maximum(np.maximum(d,-(d+1.5)),21.-Y); q=np.maximum(q,-(np.minimum(LS,SS)-.45)); q=np.maximum(q,-(swept(X,Y,Z)-1.))
        if DS=='E': q=smax(q,-np.maximum(np.abs(np.hypot(X-1.5,Z+1)-19.5)-.6,58.6-Y),.2)
        elif DS=='G': tt=np.clip((-Z-36)/26,0,1); q=smax(q,-np.maximum(np.hypot(X-(6+3.2*tt),Z+36+26*tt)-4.4,48-Y),.6)
        else: q=smax(q,-np.maximum(np.minimum.reduce([bar(Z,X,-34-6.5*i,6+.9*i,2.6,15-1.5*i,.3) for i in range(4)]),50-Y),.4)
        return q
    def carr(X,Y,Z): return np.maximum(CS,-np.maximum(np.maximum(legsolid(X,Y,Z)+1.2,41.8-Y),-62.-Z))
    FCAP=QCAP=None; fpanel=qpanel=thighshell; carrier=lambda P:carr; FPF=QPF=None
    CX=[meshsdf(k,(-30,8,-40),(110,46,110),h) for k in Lg['coxa']+Lg['coxa_servo']]
    DRUM=surf('hip_drum',lambda X,Y,Z:np.maximum(np.maximum(np.maximum(np.hypot(X,Z+10.75)-21.2,19.6-np.hypot(X,Z+10.75)),np.maximum(17.5-Y,Y-26.8)),-(np.minimum.reduce(CX)[:X.shape[0],:X.shape[1],:X.shape[2]]-.3)),(-30,8,-40),(-30+109*h,8+45*h,-40+109*h),JOINT,h).data; bpy.data.objects.remove(bpy.data.objects['hip_drum'])
PARTS={}
for n,f,m in(('front_cover',carrier(FPF),LINK if DS in 'EFG' else DARK),('rear_cover',carrier(QPF),LINK if DS in 'EFG' else DARK),('front_panel',fpanel,LINK),('rear_panel',qpanel,LINK)): PARTS[n]=surf(n,f,lo,hi,m,h).data; bpy.data.objects.remove(bpy.data.objects[n])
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
    tris(leg+'_limb',LIMB,LINK if DS in 'EFG' else DARK,B); tris(leg+'_disc',DISC,METAL,B)
    for q in('cover','panel'):
        o=bpy.data.objects.new(leg+'_'+q,PARTS[('front_' if fr else 'rear_')+q]); sc.collection.objects.link(o); o.matrix_world=B
    yk=COVER[0][COVER[0][:,2]<-80][:,1].max()
    prim('cylinder',(KN[0],yk+.5,KN[2]),1,METAL,axis=(0,1,0),name=leg+'_cap',M=B,radius=6.6,depth=1.8,vertices=6); prim('torus',(KN[0],yk+.3,KN[2]),1,ACC,axis=(0,1,0),name=leg+'_capring',M=B,major_radius=9.2,minor_radius=.8,major_segments=64)
    if DS in 'EFG':
        for nm_,dt_,M_ in(('_shin',PSH,K),('_drum',DRUM,A)): o=bpy.data.objects.new(leg+nm_,dt_); sc.collection.objects.link(o); o.matrix_world=M_
        PSH.materials[0]=JOINT if DS!='F' else DARK
        HC=surf('hip_cap',lambda X,Y,Z:smax(np.hypot(X-1.5,Z+1)-(15.5 if DS=='G' else 18.6),np.maximum(57.4-Y,Y-(61.2 if DS=='G' else 60.4)),1.),(-20,55,-22),(23,64,20),JOINT,.5,B) if DS in 'EG' else None
    else: tris(leg+'_shin',Lg['shin'][0],DARK,K)
    f=tris(leg+'_foot',Lg['foot'][0],RUB,K)
    zmin.append((leg,min((f.matrix_world@v.co).z for v in f.data.vertices)*100))
print('FEET',[(l,round(z,1)) for l,z in zmin]); GZ=min(z for _,z in zmin)*S
print('VOLUME cm3',{k:round(v,1) for k,v in VOL.items()}); NOTPRINT=tuple(k for k in VOL if k.startswith('arm_') and k!='arm_saddle')+('light1','light-1','rear_light','lidar_base','lidar_glass','lidar_cap','halo','sensor_line'); cv=sum(v*(4 if k in('new_shin','hip_drum','hip_cap') else 2 if 'cover' in k or 'panel' in k else 1) for k,v in VOL.items() if k not in NOTPRINT); print('new shells cm3',round(cv,1))
def vol(vf):
    v=vf[0];t=np.array(vf[1]);return abs(np.einsum('ij,ij->i',v[t[:,0]],np.cross(v[t[:,1]],v[t[:,2]])).sum()/6000)
json.dump(dict(vol=VOL,area=AREA,box=BOX,notprint=NOTPRINT),open(HERE+'/parts_'+DS+'.json','w'))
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
    BODY=['ORIGINAL']+[k for k in GR if k not in NOTPRINT and 'cover' not in k and 'panel' not in k and 'lidar' not in k and 'line' not in k and 'light' not in k and k not in('new_shin','hip_drum','hip_cap','saddle_cap') and not (k.startswith('arm_') and k!='arm_saddle') and k!='ORIGINAL']; fr=np.vstack([v for v,_ in stl('base_frame')])
    print('CHECK frame (mm deep)',{n:round(dig(n,fr),2) for n in BODY})
    # first contact while leaning a leg: depth saturates in thin walls, so report the ANGLE of first touch instead
    hipv=np.vstack([v for k in('coxa','coxa_servo') for v,_ in Lg[k]]); thv=np.vstack([v for k in('thigh','thigh_servo') for v,_ in Lg[k]]); shn=np.vstack([v for k in('shin','shin_servo','foot') for v,_ in Lg[k]])
    PV=lambda me:np.array([v.co for v in me.vertices])[::12]/S
    if DS in 'EFG': hipv=np.vstack([hipv,PV(DRUM)]); shn=np.vstack([shn,PV(PSH)])
    thv=np.vstack([thv,PV(PARTS['front_panel']),PV(PARTS['rear_panel'])])
    NEW=[n for n in BODY if n!='ORIGINAL']; first={}
    def sets(pi_,kn): return np.vstack([hipv,rot(thv,'y',pi_)+PO,rot(rot(shn,'y',kn)+KN,'y',pi_)+PO])
    walk=[sets(p_,k_) for p_ in(.4,.65,.9,1.15) for k_ in(-1.7,-1.0)]; full=[sets(p_,k_) for p_ in np.linspace(-1.047,2.094,9) for k_ in(-2.27,-1.1,.35)]
    for nm,S_ in(('walking poses',walk),('all poses',full)):
        for who,L_ in((('original',['ORIGINAL']),('new',NEW)) if DS in 'ABCD' else (('new',NEW),)):
            for dirn,rs_ in(('inward',np.arange(0,.79,.0524)),('outward',np.arange(0,.79,.0524))):
                hit=None
                for ro in rs_:
                    for X0 in(71.8,-75.8):
                        for q in S_:
                            w=rot(q,'x',-ro if dirn=='inward' else ro)+(X0,39,0)
                            for sg in((1,-1) if who=='new' and hit is None else (1,)):
                                for n in L_:
                                    if hit is None and dig(n,w*(1,sg,1))>.3: hit=(round(math.degrees(ro)),n)
                    if hit: break
                print('LEAN %-14s %-9s %-8s first touch: %s'%(nm,who,dirn,'%d deg (%s)'%hit if hit else 'none up to 45 deg'),flush=True)
    sv=Lg['thigh_servo'][0][0]; lm=LIMB[0]; GR['old_cover']=(CS,np.array(lo,float),h); print('CHECK pitch motor vs thigh parts',{n:round(dig(n,sv),2) for n in('old_cover','front_cover','rear_cover','front_panel','rear_panel')},'limb vs panels',{n:round(dig(n,lm),2) for n in('front_panel','rear_panel')})
    ext=lambda n,X0,f:f([ (rot(np.array([v.co for v in PARTS[n].vertices])/S,'y',t)[:,0]+X0) .__getattribute__('min' if f is min else 'max')() for t in np.linspace(.45,1.1,8)])
    print('CHECK gap front/rear thigh panels while walking (mm)',round(ext('front_panel',71.8,min)-ext('rear_panel',-75.8,max),1))
    shv=np.vstack([v for k in(('shin_servo','foot') if DS in 'EFG' else ('shin','shin_servo','foot')) for v,_ in Lg[k]]+([PV(PSH)] if DS in 'EFG' else [])); print('CHECK shin vs thigh parts, worst',{n:round(max(dig(n,rot(shv,'y',t)+KN) for t in np.linspace(-2.27,.35,14)),2) for n in('old_cover','front_cover','rear_cover','front_panel','rear_panel')})
    sys.stdout.flush(); os._exit(0)
sc.render.engine='CYCLES'; sc.cycles.samples=SPP; sc.cycles.use_denoising=True; sc.cycles.device='CPU'; sc.view_settings.view_transform='AgX'; sc.view_settings.look='AgX - Medium High Contrast'
sc.render.resolution_x,sc.render.resolution_y=1920,1280; sc.render.resolution_percentage=PCT
cam=bpy.data.cameras.new('c'); cam.lens=70; co=bpy.data.objects.new('c',cam); sc.collection.objects.link(co); sc.camera=co
V={'arm':(38,12,15.0,(.2,0,.52)),'armside':(90,4,15.4,(.15,0,.52)),'hero':(36,15,10.6,(.12,0,-.32)),'side':(90,4,10.0,(.05,0,-.42)),'front':(9,8,9.6,(.6,0,-.35)),'rear':(148,17,10.2,(-.1,0,-.35)),'top':(66,52,10.8,(.05,0,-.2)),'head':(32,12,4.9,(1.2,.1,-.1)),'leg':(118,8,5.2,(-.85,.6,-.4))}
for n in SHOTS:
    if DS in 'EFG':
        for o in ARMOBJ: o.hide_render='arm' not in n
        NA[4].hide_render='arm' in n
    az,el,d,l=V[n]; az,el=map(math.radians,(az,el)); co.location=Vector(l)+d*Vector((math.cos(el)*math.cos(az),math.cos(el)*math.sin(az),math.sin(el))); co.rotation_euler=(Vector(l)-co.location).to_track_quat('-Z','Y').to_euler()
    SW.matrix_world=Matrix.Translation((0,0,GZ))@Matrix.Rotation(az+math.pi,4,'Z')
    sc.render.filepath=HERE+'/'+DS+'_'+n+'.png'; bpy.ops.render.render(write_still=True)
