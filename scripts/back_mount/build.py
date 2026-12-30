"""Back mount for the original robot: a slotted plate on the top cover plus bolt-on plates (LiDAR, arm, universal).
Run: snap run blender -b --factory-startup -P scripts/back_mount/build.py
Frame: robot frame in mm (X forward, Y left, Z up, origin at hip-roll height). The original files are only read."""
import bpy,bmesh,math,os,json,sys
import numpy as np
from mathutils import Vector,Matrix
from mathutils.bvhtree import BVHTree
R=os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))); OUT=R+'/3d_print/back_mount/'; MSH=R+'/simulation/spotmicro_mg996r_description/meshes/'
bpy.ops.wm.read_factory_settings(use_empty=True); sc=bpy.context.scene
ZC=28.3                        # top of the cover
RT=5.5; BT=4.5; AT=5.0         # slotted plate, inner clamp plate, bolt-on plates
Z1=ZC+RT; Z2=Z1+AT             # bolt-on plates sit from Z1 to Z2
YS=18.                         # the two slots run along x at y = +-18
RX=(-52.,75.); SEG=((-45.,-15.),(-8.,28.),(35.,70.)); CB=[(x,y) for x in(-36,-4,36) for y in(-8,8)]   # slotted plate length, clamp bolts
CABLE=(18.,0.,22.,12.)         # wire opening: x, y, length, width
def rr(hx,hy,r,cx=0,cy=0,n=10):
    return [(cx+sx*(hx-r)+r*math.cos(a),cy+sy*(hy-r)+r*math.sin(a)) for sx,sy,a0 in((1,1,0),(-1,1,90),(-1,-1,180),(1,-1,270)) for a in[math.radians(a0+90*i/n) for i in range(n+1)]]
def circ(cx,cy,r,n=40,ph=0): return [(cx+r*math.cos(2*math.pi*i/n+ph),cy+r*math.sin(2*math.pi*i/n+ph)) for i in range(n)]
def hexa(cx,cy,af,ph=0): return circ(cx,cy,af/math.sqrt(3),6,ph)
def slot(p,q,w,n=12):
    p,q=np.array(p,float),np.array(q,float); a=math.atan2(*(q-p)[::-1]); return [tuple(c+w/2*np.array((math.cos(t),math.sin(t)))) for c,s in((q,-90),(p,90)) for t in[a+math.radians(s+180*i/n) for i in range(n+1)]]
def loft(rings,name='m'):
    """rings: [(z, polygon)], every polygon with the same number of points"""
    n=len(rings[0][1]); v=[(x,y,z) for z,P in rings for x,y in P]; f=[tuple(reversed(range(n))),tuple(range(n*(len(rings)-1),n*len(rings)))]
    for k in range(len(rings)-1): f+=[(k*n+i,k*n+(i+1)%n,(k+1)*n+(i+1)%n,(k+1)*n+i) for i in range(n)]
    me=bpy.data.meshes.new(name); me.from_pydata(v,[],f); me.update(); o=bpy.data.objects.new(name,me); sc.collection.objects.link(o); return o
def pr(P,z0,z1): return loft([(z0,P),(z1,P)])
def cut(o,*cs):
    for c in cs:
        m=o.modifiers.new('b','BOOLEAN'); m.operation='DIFFERENCE'; m.solver='EXACT'; m.object=c
        me=bpy.data.meshes.new_from_object(o.evaluated_get(bpy.context.evaluated_depsgraph_get())); o.modifiers.clear(); o.data=me; bpy.data.objects.remove(c)
    return o
def plate(hx,hy,r,cx,cy,z0,z1,c=1.): return loft([(z0,rr(hx-.4,hy-.4,r-.4,cx,cy)),(z0+.4,rr(hx,hy,r,cx,cy)),(z1-c,rr(hx,hy,r,cx,cy)),(z1,rr(hx-c,hy-c,r-c,cx,cy))])
def csk(x,y,zt,zb,d=3.4,D=6.6): return [pr(circ(x,y,d/2),zb-1,zt+1),loft([(zt-(D-d)/2,circ(x,y,d/2)),(zt,circ(x,y,D/2)),(zt+1,circ(x,y,D/2))])]   # M3 flat-head
def wire(z0,z1,g=0.): return pr(rr(CABLE[2]/2+g,CABLE[3]/2+g,4.,CABLE[0],CABLE[1]),z0-1,z1+1)
def box(x0,x1,y0,y1,z0,z1): return pr([(x0,y0),(x1,y0),(x1,y1),(x0,y1)],z0,z1)
def bolts(o,cx,xs): return cut(o,*[c for x in xs for y in(-YS,YS) for c in csk(cx+x,y,Z2,Z1)])      # M3x10 flat-head into the sliding nuts
P={}
# 1. slotted plate: M3 nuts slide in from the open ends of two channels; short bridges across the slots keep it in one piece
o=plate((RX[1]-RX[0])/2,24.,6.,(RX[0]+RX[1])/2,0,ZC,Z1)
for s in(1,-1): cut(o,box(RX[0]-9,RX[1]+9,s*YS-2.95,s*YS+2.95,ZC-1,ZC+2.9),*[pr(slot((a,s*YS),(b,s*YS),3.5),ZC,Z1+1) for a,b in SEG])
cut(o,*[c for x,y in CB for c in csk(x,y,Z1,ZC)],wire(ZC,Z1)); P['1_back_plate']=o
# 2. clamp plate inside the cover, with pockets that hold the M3 nuts
zi=ZC-2.1; o=plate(42.,24.,5.,0,0,zi-BT,zi,.5); cut(o,*[pr(circ(x,y,1.7),zi-BT-1,zi+1) for x,y in CB],*[pr(hexa(x,y,5.8),zi-BT-1,zi-BT+2.5) for x,y in CB],wire(zi-BT,zi,1.)); P['2_clamp_plate']=o
# 3. LiDAR plate for the RPLIDAR C1 (four M2.5 holes on 43 x 43 mm). Drawn at its rear position, behind the arm
LX=-79.; o=plate((49.5+30.)/2,30.,6.,LX+(49.5-30.)/2,0,Z1,Z2); bolts(o,LX,(34.5,44.5))
cut(o,*[pr(circ(LX+sx*21.5,sy*21.5,1.4),Z1-1,Z2+1) for sx in(1,-1) for sy in(1,-1)],*[pr(circ(LX+sx*21.5,sy*21.5,2.7),Z1-1,Z1+2.6) for sx in(1,-1) for sy in(1,-1)],pr(rr(12,12,5,LX,0),Z1-1,Z2+1),pr(rr(5,8,3,LX+39.5,0),Z1-1,Z2+1)); P['3_lidar_plate_RPLIDAR_C1']=o
# 4. plate for the ALVE-X arm: four M4 holes on 100 x 100 mm (measured in "Robot - Base.stl"), nuts held from below, two ribs beside the slotted plate
AX=6.; AXL=34.; AR=50.            # arm centre: alone, or moved forward when the LiDAR sits behind it
def join(o,*cs):
    for c in cs: m=o.modifiers.new('b','BOOLEAN'); m.operation='UNION'; m.solver='EXACT'; m.object=c; me=bpy.data.meshes.new_from_object(o.evaluated_get(bpy.context.evaluated_depsgraph_get())); o.modifiers.clear(); o.data=me; bpy.data.objects.remove(c)
    return o
o=plate(62.,62.,12.,AX,0,Z1,Z2); cut(o,*[pr(circ(AX+sx*92.3,sy*92.3,46.3,96),Z1-1,Z2+1) for sx,sy in((1,0),(-1,0),(0,1),(0,-1))]); bolts(o,AX,(-30,30))
join(o,*[pr(rr(40.,2.,1.9,AX,s_*28.5),Z1-4.,Z1+1.) for s_ in(1,-1)])
cut(o,*[c for sx in(1,-1) for sy in(1,-1) for c in(pr(circ(AX+sx*AR,sy*AR,2.25),Z1-1,Z2+1),pr(hexa(AX+sx*AR,sy*AR,7.3),Z1-1,Z1+2.4))],pr(rr(20.,11.,5.,AX,0),Z1-1,Z2+1)); P['4_arm_plate_ALVE-X']=o
# 5. universal plate: M3 holes every 10 mm for a camera, a Pi, a handle...
UX=25.; o=plate(45.,30.,6.,UX,0,Z1,Z2); bolts(o,UX,(-30,30)); cut(o,*[pr(circ(UX+x,y,1.65,24),Z1-1,Z2+1) for x in range(-40,41,10) for y in range(-25,26,10) if min(math.hypot(abs(x)-30,abs(y)-YS),9)>6.5]); P['5_universal_plate']=o
# 6. the original top cover, same shape, with the holes already in it (the original file is only read)
bpy.ops.wm.stl_import(filepath=R+'/3d_print/stl_modified/Cover_Top_80.stl'); o=bpy.context.object; o.data.transform(Matrix(((0,0,1,-71.5),(1,0,0,0),(0,1,0,7),(0,0,0,1)))@o.matrix_world); o.matrix_world=Matrix()
bm=bmesh.new(); bm.from_mesh(o.data); bmesh.ops.remove_doubles(bm,verts=bm.verts,dist=1e-4); bm.to_mesh(o.data); bm.free(); V0=np.array([v.co for v in o.data.vertices])
cut(o,*[pr(circ(x,y,1.8),20,32) for x,y in CB],wire(20,32)); P['6_top_cover_with_holes']=o
def clean(o):
    bm=bmesh.new(); bm.from_mesh(o.data); bmesh.ops.remove_doubles(bm,verts=bm.verts,dist=1e-4); bmesh.ops.dissolve_degenerate(bm,edges=bm.edges,dist=1e-4); bmesh.ops.triangulate(bm,faces=bm.faces); bmesh.ops.recalc_face_normals(bm,faces=bm.faces)
    bad=sum(not e.is_manifold for e in bm.edges); vol=bm.calc_volume(); ar=sum(f.calc_area() for f in bm.faces); todo=set(bm.verts); n=0
    while todo:
        n+=1; st=[todo.pop()]
        while st:
            for e in st.pop().link_edges:
                for v in e.verts:
                    if v in todo: todo.discard(v); st.append(v)
    bm.to_mesh(o.data); bm.free(); return bad,vol,ar,n
info={}
for n,o in P.items(): bad,vol,ar,k=clean(o); info[n]=dict(vol=vol,area=ar,open_edges=bad,pieces=k); print('PART',n,'open edges',bad,'pieces',k,'volume cm3',round(vol/1000,2))
if __name__=='__main__':
    back=Matrix(((0,1,0,0),(0,0,1,-7),(1,0,0,71.5),(0,0,0,1)))                       # cover back to its original print position
    for n,o in P.items():
        q=o.copy(); q.data=o.data.copy(); sc.collection.objects.link(q)
        if n[0]=='6': q.data.transform(back)
        else:                                                                         # flat side down: top face on the bed, no supports
            q.data.transform(Matrix.Rotation(math.pi,4,'X')); c=np.array([v.co for v in q.data.vertices]); q.data.transform(Matrix.Translation((-(c[:,0].min()+c[:,0].max())/2,-(c[:,1].min()+c[:,1].max())/2,-c[:,2].min())))
        for x in bpy.context.selected_objects: x.select_set(False)
        q.select_set(True); bpy.ops.wm.stl_export(filepath=OUT+n+'.stl',export_selected_objects=True); info[n]['size']=[round(d,1) for d in q.dimensions]; bpy.data.objects.remove(q)
    for n,k in(('1_back_plate','mount_back_plate'),('2_clamp_plate','mount_clamp_plate'),('3_lidar_plate_RPLIDAR_C1','mount_lidar_plate'),('4_arm_plate_ALVE-X','mount_arm_plate')):   # same parts in the robot's frame, in metres, for the URDF
        q=P[n].copy(); q.data=P[n].data.copy(); sc.collection.objects.link(q); q.data.transform(Matrix.Translation((-(LX if n[0]=='3' else AX if n[0]=='4' else 0),0,0))); q.data.transform(Matrix.Scale(.001,4))
        for x in bpy.context.selected_objects: x.select_set(False)
        q.select_set(True); bpy.ops.wm.stl_export(filepath=MSH+k+'.stl',export_selected_objects=True); bpy.data.objects.remove(q)
    json.dump(info,open(os.path.dirname(os.path.abspath(__file__))+'/parts.json','w'),indent=1)
    # ---- fit checks against the original robot
    def load(n):
        bpy.ops.wm.stl_import(filepath=MSH+n+'.stl'); o=bpy.context.object; me=o.data; me.transform(o.matrix_world); bm=bmesh.new(); bm.from_mesh(me); bmesh.ops.remove_doubles(bm,verts=bm.verts,dist=1e-6); bm.verts.ensure_lookup_table()
        v=np.array([x.co for x in bm.verts])*1000; f=[[a.index for a in t.verts] for t in bm.faces]; bm.free(); bpy.data.objects.remove(o); return v,f
    def tree(v,f): return BVHTree.FromPolygons(v.tolist(),f)
    def ov(o): return np.array([v.co for v in o.data.vertices]),[list(p.vertices) for p in o.data.polygons]
    fr=tree(*load('base_frame')); cv=tree(*load('base_covers'))
    T={n:tree(*ov(o)) for n,o in P.items()}
    print('CHECK clamp plate touching frame:',len(T['2_clamp_plate'].overlap(fr)),'faces'); print('CHECK clamp plate cutting the original covers:',len(T['2_clamp_plate'].overlap(cv)),'faces')
    print('CHECK back plate cutting the original covers:',len(T['1_back_plate'].overlap(cv)),'faces')
    for a,b in(('4_arm_plate_ALVE-X','fr'),('4_arm_plate_ALVE-X','cv')): print('CHECK arm plate cutting the robot, both positions:',[len(BVHTree.FromPolygons((ov(P[a])[0]+(dx,0,0)).tolist(),ov(P[a])[1]).overlap(dict(fr=fr,cv=cv)[b])) for dx in(0,AXL-AX)],'faces')
    aL=ov(P['4_arm_plate_ALVE-X'])[0]+(AXL-AX,0,0); lL=ov(P['3_lidar_plate_RPLIDAR_C1'])[0]; print('CHECK gap arm plate to LiDAR plate %.1f mm'%(aL[:,0].min()-lL[:,0].max()))
    v,_=ov(P['6_top_cover_with_holes']); print('CHECK cover outer size before/after',V0.min(0).round(2),V0.max(0).round(2),v.min(0).round(2),v.max(0).round(2))
    for lab,x0 in(('alone',AX),('with LiDAR',AXL)):      # M4x12 through the 5 mm foot and 5 mm plate: tip at Z2+5-12
        gaps=[]
        for sx in(1,-1):
            for sy in(1,-1):
                for r in(0,2,4.3):
                    for t in range(0,360,45):
                        q=Vector((x0+sx*AR+r*math.cos(math.radians(t)),sy*AR+r*math.sin(math.radians(t)),200.))
                        for b in(fr,cv):
                            h=b.ray_cast(q,Vector((0,0,-1)))[0]
                            if h: gaps.append(Z2+5-12-h.z)
        print('CHECK arm screw tips above the body, arm',lab+':',('smallest gap %.1f mm'%min(gaps)) if gaps else 'nothing under them')
    # legs: highest point reached under the bolt-on plates
    PO=np.array((0,27.5,-10.75)); KN=np.array((11.056,29,-85.936)); L={k:load('L_'+k)[0] for k in('coxa','coxa_servo','thigh','thigh_servo','shin','shin_servo','foot')}
    def rot(v,ax,t): c,s_=math.cos(t),math.sin(t); return v@np.array([[1,0,0],[0,c,-s_],[0,s_,c]] if ax=='x' else [[c,0,s_],[0,1,0],[-s_,0,c]]).T
    hip=np.vstack([L['coxa'],L['coxa_servo']]); th=np.vstack([L['thigh'],L['thigh_servo']]); sh=np.vstack([L['shin'],L['shin_servo'],L['foot']])[::3]
    for lab,(xa,xb,ya) in(('arm base, alone',(AX-62.5,AX+62.5,62.5)),('arm base, with LiDAR',(AXL-62.5,AXL+62.5,62.5)),('LiDAR plate',(LX-30,LX+49.5,30)),('back plate',(RX[0],RX[1],24))):
        for what,PS,KS in(('legs in walking poses',(.4,.65,.9,1.15),(-1.7,-1.35,-1.)),('legs in any pose',np.linspace(-1.05,2.09,9),(-2.27,-1.6,-.9,.35))):
            first=None
            for dg in range(-45,46,3):
                for X0 in(71.8,-75.8):
                    for p_ in PS:
                        for k_ in KS:
                            w=rot(np.vstack([hip,rot(th,'y',p_)+PO,rot(rot(sh,'y',k_)+KN,'y',p_)+PO]),'x',math.radians(dg))+(X0,39,0); m=(w[:,0]>xa)&(w[:,0]<xb)&(np.abs(w[:,1])<ya)&(w[:,2]>(ZC if lab=='back plate' else Z1-2.5 if 'arm' in lab else Z1))&(w[:,2]<(Z2+60 if 'arm' in lab else Z2))
                            if m.any() and(first is None or abs(dg)<abs(first[0])): first=(dg,round(math.degrees(p_)),round(math.degrees(k_)))
            print('CHECK',what,'reach the box around the',lab+':',('at hip lean %d deg, thigh %d, knee %d'%first) if first else 'never, up to 45 deg lean')
    sys.stdout.flush(); os._exit(0)
