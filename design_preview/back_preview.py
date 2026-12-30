"""Pictures of the ORIGINAL robot with the back mount. Args after --: shots, samples, scale %"""
import sys,os
D=os.path.dirname(os.path.abspath(__file__)); ARG=sys.argv[sys.argv.index('--')+1:]; G={'__name__':'mount','__file__':D+'/../scripts/back_mount/build.py'}
exec(compile(open(G['__file__']).read(),'build','exec'),G); PARTS={n:([tuple(v.co) for v in o.data.vertices],[list(p.vertices) for p in o.data.polygons]) for n,o in G['P'].items()}
sys.argv=sys.argv[:sys.argv.index('--')]+['--','Y']+ARG
s=open(D+'/pro.py').read(); exec(compile(s[:s.index('def bar(u,v')],'pre','exec'))
import numpy as _n
YL=mat('yl',(.80,.42,.002),.36); BK=mat('bk',(.016,.0165,.018),.46); BL=mat('bl',(.010,.045,.16),.42); GY=mat('gy',(.20,.21,.225),.42); ST=mat('st',(.62,.63,.65),.28,0,0,1); GL=mat('gl',(.004,.004,.005),.08,1); SHELL=YL; BLK=BK
def grp(f):
    a=set(sc.objects); f(); return [o for o in sc.objects if o not in a]
P_={n:(_n.array(v),f) for n,(v,f) in PARTS.items()}
def robot():
    cov=stl('base_covers')
    for i,(v,f) in enumerate(cov):
        top=abs(v[:,2].max()-28.3)<.15 and v[:,0].max()>80
        if top: tris('cover',P_['6_top_cover_with_holes'],YL)
        else: tris('cov%d'%i,(v,f),YL)
    for i,vf in enumerate(stl('base_frame')): tris('fr%d'%i,vf,BK)
    PO=(0,27.5,-10.75);KN=(11.056,29,-85.936); Rx=lambda v:Matrix.Rotation(v,4,'X');Ry=lambda v:Matrix.Rotation(v,4,'Y');Tr=lambda p:Matrix.Translation(Vector(p)*S);MIR=Matrix.Diagonal((1,-1,1,1)); L={k:stl('L_'+k) for k in('coxa','thigh','shin','foot','coxa_servo','thigh_servo','shin_servo')}
    for leg,pi_ in(('fl',.80),('fr',.80),('rl',.80),('rr',.80)):
        X0=71.8 if leg[0]=='f' else -75.8; A=(Matrix() if leg[1]=='l' else MIR)@Tr((X0,39,0))@Rx(.05); B=A@Tr(PO)@Ry(pi_); f=lambda k:(KN[2]*math.cos(pi_)-KN[0]*math.sin(pi_))-93.2*math.cos(pi_+k); a_,b_=-2.2,-pi_
        for _ in range(50): m=(a_+b_)/2; a_,b_=(m,b_) if f(m)>-150 else (a_,m)
        K=B@Tr(KN)@Ry(m)
        for k,M,mt in(('coxa',A,BK),('coxa_servo',A,BL),('thigh',B,YL),('thigh_servo',B,BL),('shin',K,BK),('shin_servo',K,BL),('foot',K,BK)):
            for vf in L[k]: tris(leg+k,vf,mt,M)
RB=grp(robot); bpy.context.view_layer.update(); GZ=min((o.matrix_world@v.co).z for o in RB if o.name[2:6]=='foot' for v in o.data.vertices)
Z1,Z2,YS,AX,LX=[G[k] for k in('Z1','Z2','YS','AX','LX')]
def screw(x,y,z,r_=2.6): prim('cylinder',(x,y,z-.35),1,ST,axis=(0,0,1),name='sc',radius=r_,depth=1.,vertices=32); prim('cylinder',(x,y,z+.12),1,BK,axis=(0,0,1),name='sc',radius=r_*.42,depth=.3,vertices=6)
def rail(): tris('rail',P_['1_back_plate'],BK); [screw(x,y,Z1) for x,y in G['CB']]
RL=grp(rail)
def lid(ox,rotz):
    M=Matrix.Translation(Vector((ox,0,0))*S)@Matrix.Rotation(rotz,4,'Z')@Matrix.Translation(Vector((-LX,0,0))*S)
    def f():
        tris('lp',P_['3_lidar_plate_RPLIDAR_C1'],GY,M); a=set(sc.objects)
        for x in(34.5,44.5):
            for y in(-YS,YS): screw(LX+x,y,Z2)
        c=lambda X,Y,Z:rbox(X,Y,Z,(LX,0,Z2+11.55),(27.8,27.8,11.55),7.); surf('l1',lambda X,Y,Z:np.maximum(rbox(X,Y,0*Z,(LX,0,0),(27.8,27.8,1e3),8.),np.abs(Z-Z2-11.55)-11.5),(LX-30,-30,Z2-2),(LX+30,30,Z2+26),BK,.5)
        surf('l2',lambda X,Y,Z:smax(np.hypot(X-LX,Y)-25.6,np.abs(Z-Z2-32.2)-9.1,1.2),(LX-28,-28,Z2+21),(LX+28,28,Z2+44),GL,.5); prim('cylinder',(LX,0,Z2+41.35),1,GY,axis=(0,0,1),name='lt',radius=11,depth=.3,vertices=64)
        bpy.context.view_layer.update()
        for o in set(sc.objects)-a: o.matrix_world=M@o.matrix_world
    return grp(f)
L_R=lid(LX,0.); L_C=lid(5.,math.pi)
sys.path.insert(0,D+'/../scripts/back_mount'); _av=sys.argv; sys.argv=['x']; import arm_weight as AW; sys.argv=_av
OG=YL if 'orange' not in ARG else mat('og',(.80,.17,.004),.36); BG=mat('bg',(.030,.031,.034),.42)
KEEP=[]
def arm(ax_,Q_):
    M0=Matrix.Translation(Vector((ax_-AX,0,0))*S); tris('ap',P_['4_arm_plate_ALVE-X'],GY,M0); [screw(ax_+x,y,Z2) for x in(-30,30) for y in(-YS,YS)]; [screw(ax_+x,y,Z2+5.4,3.6) for x in(-50,50) for y in(-50,50)]
    for n,T in AW.fk({k:math.radians(v) for k,v in Q_.items()}).items():
        f=AW.U+'meshes/%s.STL'%n
        if not os.path.exists(f): continue
        t=AW.stl(f).reshape(-1,3); v,ix=_n.unique((t*1e6).round().astype(_n.int64),axis=0,return_inverse=True); v=v/1e3; F_=[q for q in ix.reshape(-1,3).tolist() if len(set(q))==3]; v=v@T[:3,:3].T+T[:3,3]*1e3
        v=_n.c_[-v[:,1]+ax_,v[:,0],v[:,2]+Z2]; KEEP.append((ax_,str(Q_),n,v,F_))
        if n not in('link_2','link_4','link_6'): tris('arm_'+n,(v,F_),BG); continue
        r_=list(range(len(v)))
        def fd(i):
            while r_[i]!=i: r_[i]=r_[r_[i]]; i=r_[i]
            return i
        for q in F_:
            for b in q[1:]: r_[fd(q[0])]=fd(b)
        cc={}
        for q in F_: cc.setdefault(fd(q[0]),[]).append(q)
        raw=t*1e3
        for k_,fs in cc.items():
            id_=sorted({i for q in fs for i in q}); mp={i:j for j,i in enumerate(id_)}; loc=_n.linalg.inv(T)[:3,:3]@(_n.c_[v[id_][:,1],-(v[id_][:,0]-ax_),v[id_][:,2]-Z2].T); ext=_n.ptp(loc,axis=1); motor=n=='link_2' and ext.max()<100
            if len(KEEP)<9 and ext.max()>8: print('COMP',n,len(fs),ext.round(1),'motor' if motor else '')
            tris('arm_'+n,(v[id_],[[mp[i] for i in q] for q in fs]),BK if motor else OG)
WORK={'joint_2':15,'joint_3':20,'joint_5':25}; FOLD={'joint_2':45,'joint_3':62,'joint_5':20}
AR=grp(lambda:arm(AX,WORK)); AF=grp(lambda:arm(AX,FOLD)); AB=grp(lambda:arm(G['AXL'],WORK))
def uni(): tris('up',P_['5_universal_plate'],GY); [screw(G['UX']+x,y,Z2) for x in(-30,30) for y in(-YS,YS)]
UN=grp(uni)
if 'fit' in SHOTS:
    from mathutils.bvhtree import BVHTree
    tr=lambda v,f:BVHTree.FromPolygons(_n.asarray(v).tolist(),f); body=[tr(v,f) for k in('base_covers','base_frame') for v,f in stl(k)]; lp=tr(*P_['3_lidar_plate_RPLIDAR_C1']); lbox=tr([(LX+a*27.8,b*27.8,Z2+c*41.3) for a in(-1,1) for b in(-1,1) for c in(0,1)],[(0,1,3,2),(4,6,7,5),(0,4,5,1),(2,3,7,6),(0,2,6,4),(1,5,7,3)])
    for key in dict.fromkeys((k[0],k[1]) for k in KEEP):
        L_={k[2]:tr(k[3],k[4]) for k in KEEP if (k[0],k[1])==key}; hv=_n.vstack([k[3] for k in KEEP if (k[0],k[1])==key]); far=[(a,b) for a,b in(('base_link','link_2'),('base_link','link_3'),('base_link','link_4'),('base_link','link_5'),('base_link','link_6'),('link_1','link_3'),('link_1','link_4'),('link_1','link_5'),('link_1','link_6'),('link_2','link_4'),('link_2','link_5'),('link_2','link_6'))]
        print('FIT arm at',key,'| self hits',[(a,b,len(L_[a].overlap(L_[b]))) for a,b in far if L_[a].overlap(L_[b])],'| hits robot',sum(len(x.overlap(y)) for x in L_.values() for y in body),'| LiDAR at rear',sum(len(x.overlap(y)) for x in L_.values() for y in(lp,lbox)),'| height above ground %.0f mm'%(hv[:,2].max()-GZ/S),'reach ahead of nose %.0f'%(hv[:,0].max()-154))
    sys.stdout.flush(); os._exit(0)
t=s[s.index("area((2.5,3.5,6.5)"):s.index("cam_=bpy.data")]; t=t.replace("'AgX'; sc.view_settings.look='AgX - Medium High Contrast'","'Khronos PBR Neutral'").replace("exposure=0.","exposure=-.35"); exec(compile("def area"+s.split("def area")[1].split("area((2.5")[0]+t,'studio','exec'))
cam_=bpy.data.cameras.new('c'); cam_.lens=85; co=bpy.data.objects.new('c',cam_); sc.collection.objects.link(co); sc.camera=co
V={'mount':(38,26,12.8,(.08,0,-.52),RL),'lidar':(38,20,13.6,(.08,0,-.30),RL+L_C),'arm':(38,14,24.,(.75,0,.95),RL+AR),'fold':(38,14,20.,(.35,0,.65),RL+AF),'both':(112,14,24.,(.65,0,.95),RL+AB+L_R),'armside':(90,4,24.,(.75,0,.95),RL+AR),'uni':(38,24,12.4,(.08,0,-.45),RL+UN)}
for n in SHOTS:
    az,el,d_,l,vis=V[n]
    for o in RL+L_R+L_C+AR+AF+AB+UN: o.hide_render=o not in vis
    az,el=map(math.radians,(az,el)); co.location=Vector(l)+d_*Vector((math.cos(el)*math.cos(az),math.cos(el)*math.sin(az),math.sin(el))); co.rotation_euler=(Vector(l)-co.location).to_track_quat('-Z','Y').to_euler()
    SW.matrix_world=Matrix.Translation((0,0,GZ))@Matrix.Rotation(az+math.pi,4,'Z'); sc.render.filepath=D+'/back_'+n+'.png'; bpy.ops.render.render(write_still=True)
