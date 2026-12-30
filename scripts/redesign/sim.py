import os as _os; _HERE=_os.path.dirname(_os.path.abspath(__file__)); _ROOT=_os.path.dirname(_os.path.dirname(_HERE))  # paths made local
import mujoco,numpy as np,re,sys
KG=9.80665e-2
src=open(_ROOT+'/simulation/spotmicro_mg996r_description/urdf/spotmicro_mg996r.urdf').read()
src=re.sub(r'\s*<visual>.*?</visual>','',src,flags=re.S)
src=src.replace('<robot name="spotmicro_mg996r">','<robot name="spotmicro_mg996r"><mujoco><compiler fusestatic="false" discardvisual="true"/></mujoco>')
LEG=['front_left','front_right','rear_left','rear_right'];JN=['hip_roll','hip_pitch','knee']
A=np.array([.01382,-.10742])*.8;l1=np.hypot(*A);a0=np.arctan2(A[0],-A[1]);l2=.0932;RF=.0192
def ik(x,h):
    """foot centre (x forward, h below hip-pitch axis), knee behind -> pitch,knee (rot about +Y)"""
    d=np.hypot(x,h);c=np.clip((l1**2+l2**2-d**2)/(2*l1*l2),-1,1);kin=np.arccos(c)
    be=np.arccos(np.clip((l1**2+d**2-l2**2)/(2*l1*d),-1,1))
    ph=np.arctan2(x,h)          # direction of foot (fwd +)
    th=ph-be                    # upper-link direction (fwd +), knee behind
    q1=-(th-a0)                 # +Y rotation moves -Z toward -X
    sh=th+(np.pi-kin)           # shin direction
    q2=-sh-q1
    return q1,q2
def model(lim,kp=18,kd=.35,fr=.9):
    sp=mujoco.MjSpec.from_string(src)
    b=sp.body('base_link');b.add_freejoint()
    w=sp.worldbody;g=w.add_geom();g.type=mujoco.mjtGeom.mjGEOM_PLANE;g.size=[5,5,.1];g.friction=[fr,.005,.0001]
    for l in LEG:
        for j in JN:
            a=sp.add_actuator();a.name=l+'_'+j;a.target=a.name;a.trntype=mujoco.mjtTrn.mjTRN_JOINT
            a.set_to_position(kp=kp,kv=kd);a.forcelimited=1;a.forcerange=[-lim,lim]
            sp.joint(l+'_'+j).armature=.004
    sp.option.timestep=.001
    return sp.compile()
if __name__=='__main__':
    m=model(1.08);W=m.body_mass.sum();print('mass',W)
    # static analysis: vertical load at foot, torque about each joint; share = fraction of weight
    print('stance  pitch  knee  | knee,pitch torque kg.cm: 4 legs / 2 legs (trot)')
    for H in (100,110,120,130,140,150,160,170):     # H: ground to hip pitch axis
        h=H/1e3-RF
        for x in (0.,):
            q1,q2=ik(x,h); kx=A[0]*np.cos(q1)+A[1]*np.sin(q1)  # x of knee
            kx=A[0]*np.cos(q1)+A[1]*np.sin(q1)
            r=[W*s*100*abs(x-kx) for s in(.25,.5)]; rs=[W*s*100*.0565 for s in(.25,.5)]
            print(H,np.degrees([q1,q2]).round(0),'knee %.1f / %.1f   roll %.1f / %.1f'%(*r,*rs))
