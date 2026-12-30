import os as _os; _HERE=_os.path.dirname(_os.path.abspath(__file__)); _ROOT=_os.path.dirname(_os.path.dirname(_HERE))  # paths made local
from walk import *
from PIL import Image
import os
os.makedirs(_HERE+'/output',exist_ok=True);os.chdir(_ROOT+'/simulation/spotmicro_mg996r_description/urdf')
s=open('spotmicro_mg996r.urdf').read().replace('<robot name="spotmicro_mg996r">','<robot name="spotmicro_mg996r"><mujoco><compiler fusestatic="false" discardvisual="false" strippath="false" meshdir="'+_ROOT+'/simulation/spotmicro_mg996r_description/urdf/'+'"/></mujoco>')
sp=mujoco.MjSpec.from_string(s);sp.body('base_link').add_freejoint()
sp.visual.global_.offwidth=1400;sp.visual.global_.offheight=1000
w=sp.worldbody;g=w.add_geom();g.type=mujoco.mjtGeom.mjGEOM_PLANE;g.size=[3,3,.1];g.rgba=[.93,.94,.95,1]
for p,q in(((1,1,2),.6),((-1,-1.5,1.5),.5)):
    l=w.add_light();l.pos=p;l.dir=[-p[0],-p[1],-p[2]];l.diffuse=[q]*3
m=sp.compile();d=mujoco.MjData(m)
print('loaded with meshes:',m.nmesh,'mass',m.body_mass.sum().round(3))
d.qpos[2]=.1868;d.qpos[3]=1
for l in LEG:
    for j,v in zip(JN,leg_q(0,.176,SG[l],.04)): d.qpos[m.jnt_qposadr[m.joint(l+'_'+j).id]]=v
mujoco.mj_forward(m,d)
r=mujoco.Renderer(m,900,1200);o=mujoco.MjvOption();o.geomgroup[:]=1
hide=[i for i in range(m.ngeom) if m.geom_type[i]!=mujoco.mjtGeom.mjGEOM_MESH and m.geom_type[i]!=0]
for i in hide:m.geom_rgba[i,3]=0
ims=[]
for az,el,x in((140,-18,0),(90,-5,0),(-40,-22,0),(180,-5,0)):
    c=mujoco.MjvCamera();c.lookat[:]=[0,0,.11];c.distance=.66;c.azimuth=az;c.elevation=el
    r.update_scene(d,c,o);ims.append(Image.fromarray(r.render()))
W=Image.new('RGB',(2400,1800))
for i,a in enumerate(ims): W.paste(a,((i%2)*1200,(i//2)*900))
W.save(_HERE+'/output/robot.png')
# x-ray: hide body covers and thigh shells
for i in range(m.ngeom):
    if m.geom_type[i]==mujoco.mjtGeom.mjGEOM_MESH:
        n=m.mesh(m.geom_dataid[i]).name
        if 'servo' not in n: m.geom_rgba[i,3]=.0 if 'covers' in n else .28
c=mujoco.MjvCamera();c.lookat[:]=[0,0,.11];c.distance=.56;c.azimuth=140;c.elevation=-18
r.update_scene(d,c,o);Image.fromarray(r.render()).save(_HERE+'/output/servos.png')
