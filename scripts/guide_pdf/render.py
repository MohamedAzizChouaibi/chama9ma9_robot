import os as _os; _HERE=_os.path.dirname(_os.path.abspath(__file__)); _ROOT=_os.path.dirname(_os.path.dirname(_HERE))  # paths made local
import os; os.environ.setdefault('MUJOCO_GL','egl')
import mujoco,numpy as np,json,re,trimesh
from PIL import Image
D=_ROOT+'/simulation/spotmicro_mg996r_description/'
OUT=_HERE+'/img/'; os.makedirs(OUT,exist_ok=True)
u=open(D+'urdf/spotmicro_mg996r.urdf').read()
u=re.sub(r'(<robot[^>]*>)',r'\1<mujoco><compiler meshdir="%smeshes" discardvisual="false" fusestatic="false" strippath="true" balanceinertia="true"/></mujoco>'%D,u,1)
s=mujoco.MjSpec.from_string(u)
s.visual.global_.offwidth=2400; s.visual.global_.offheight=1800
s.visual.quality.shadowsize=8192
s.visual.headlight.ambient=[.42]*3; s.visual.headlight.diffuse=[.38]*3; s.visual.headlight.specular=[.12]*3
s.worldbody.add_light(pos=[.6,.8,1.6],dir=[-.35,-.45,-1],diffuse=[.55]*3,castshadow=False)
s.worldbody.add_light(pos=[.6,-.8,1.0],dir=[-.4,.6,-.6],diffuse=[.3]*3,castshadow=False)
s.visual.global_.fovy=25
m=s.compile(); d=mujoco.MjData(m)
vis=[g for g in range(m.ngeom) if m.geom_type[g]==mujoco.mjtGeom.mjGEOM_MESH]
for g in range(m.ngeom):
    if g not in vis: m.geom_rgba[g,3]=0; m.geom_group[g]=5
    elif m.geom_rgba[g][:3].max()<.2: m.geom_rgba[g][:3]=[.2,.2,.23]
    elif m.geom_rgba[g][2]>.5: m.geom_rgba[g][:3]=[.12,.38,.85]
    else:
        m.geom_rgba[g][:3]=[1,.72,.12]
J=lambda n:m.jnt_qposadr[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,n)]
def pose(**k):
    for l in ['front_left','front_right','rear_left','rear_right']:
        r,p,kn=k.get(l,(0.08*(-1 if 'left' in l else 1),.65,-1.14))
        d.qpos[J(l+'_hip_roll')]=r;d.qpos[J(l+'_hip_pitch')]=p;d.qpos[J(l+'_knee')]=kn
    mujoco.mj_forward(m,d)
R=mujoco.Renderer(m,1800,2400)
opt=mujoco.MjvOption(); opt.geomgroup[:]=1; opt.geomgroup[5]=0
def shot(name,az,el,dist,look=(0.01,0,-.09),sel=None):
    c=mujoco.MjvCamera(); c.azimuth=az;c.elevation=el;c.distance=dist;c.lookat[:]=look
    keep=m.geom_rgba.copy()
    if sel is not None:
        for g in vis:
            if not sel(g): m.geom_group[g]=5
    R.update_scene(d,c,opt); im=R.render().copy()
    R.enable_segmentation_rendering(); R.update_scene(d,c,opt); sg=R.render()[...,0]>=0; R.disable_segmentation_rendering()
    for g in vis: m.geom_group[g]=0
    a=Image.fromarray(np.dstack([im,(sg*255).astype(np.uint8)])).convert('RGBa').resize((1920,1440),Image.LANCZOS).convert('RGBA')
    bb=a.getbbox(); a.crop(bb).save(OUT+name+'.png')
    # projection
    f=1/np.tan(np.radians(m.vis.global_.fovy)/2)
    A,E=np.radians(az),np.radians(el)
    fw=np.array([np.cos(E)*np.cos(A),np.cos(E)*np.sin(A),np.sin(E)]);rt=np.array([np.sin(A),-np.cos(A),0]);up=np.cross(rt,fw)
    pos=np.array(look)-fw*dist; o={}
    for b in range(1,m.nbody):
        v=d.xpos[b]-pos;z=v@fw
        o[m.body(b).name]=[round(float(((v@rt)/z*f*720+960-bb[0])/(bb[2]-bb[0])),3),round(float((720-(v@up)/z*f*720-bb[1])/(bb[3]-bb[1])),3)]
    print(name,bb,json.dumps(o)); m.geom_rgba[:]=keep
pose(); shot('hero',145,-16,.84,(0.01,0,-.105))
shot('side',90,-4,.78); shot('front',180,-6,.78)
pose(front_left=(-.08,.95,-1.75),rear_right=(.08,.85,-1.7)); shot('trot',128,-10,.84,(0.01,0,-.105)); shot('trot_side',90,-3,.78)
pose(front_right=(.08,.95,-1.75)); shot('crawl',145,-14,.78)
pose(**{l:(.08*(-1 if 'left' in l else 1),1.05,-1.95) for l in ['front_left','front_right','rear_left','rear_right']}); shot('sit',145,-14,.78)
pose(); leg=lambda g:'front_left' in m.body(m.geom_bodyid[g]).name
shot('leg',55,-8,.7,(.1,.07,-.1),leg)
keepg=[(g) for g in vis if m.geom_rgba[g][2]>.5]
shot('servos',145,-16,.78,sel=lambda g:g in keepg)
# single parts
def part(name,items,az,el):
    s=mujoco.MjSpec(); s.visual.global_.offwidth=1600;s.visual.global_.offheight=1200
    s.visual.headlight.ambient=[.42]*3; s.visual.headlight.diffuse=[.5]*3
    s.worldbody.add_light(pos=[0.3,.3,.6],dir=[-.4,-.4,-1],diffuse=[.5]*3)
    ms=[]
    for i,(f,rgba,off) in enumerate(items):
        t=trimesh.load(_ROOT+'/3d_print/'+f); t.apply_translation(off); t.apply_scale(.01); p=OUT+'p%d.stl'%i; t.export(p); ms.append(t.bounds)
        me=s.add_mesh(name='m%d'%i,file=p); s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH,meshname='m%d'%i,rgba=rgba)
    mm=s.compile();dd=mujoco.MjData(mm);mujoco.mj_forward(mm,dd);r=mujoco.Renderer(mm,1200,1600)
    b=np.array(ms);lo=b[:,0].min(0);hi=b[:,1].max(0)
    c=mujoco.MjvCamera();c.azimuth=az;c.elevation=el;c.lookat[:]=(lo+hi)/2;c.distance=1.6*np.linalg.norm(hi-lo)
    r.update_scene(dd,c);im=r.render().copy();r.enable_segmentation_rendering();r.update_scene(dd,c);sg=r.render()[...,0]>=0
    a=Image.fromarray(np.dstack([im,(sg*255).astype(np.uint8)])).convert('RGBa').resize((800,600),Image.LANCZOS).convert('RGBA');a.crop(a.getbbox()).save(OUT+name+'.png')
part('servo',[('reference/ref_MG996R.stl',[.12,.38,.85,1],(0,0,0)),('reference/ref_25T_disc.stl',[.75,.76,.8,1],(0,0,9))],130,-22)
part('fit',[('stl_modified/FitTester_MG996R.stl',[1,.72,.12,1],(0,0,0))],130,-35)
