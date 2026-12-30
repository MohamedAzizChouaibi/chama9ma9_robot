import os as _os; _HERE=_os.path.dirname(_os.path.abspath(__file__)); _ROOT=_os.path.dirname(_os.path.dirname(_HERE))  # paths made local
import mujoco,numpy as np,re,sys,itertools
R=_ROOT+'/simulation/spotmicro_mg996r_description/urdf/spotmicro_mg996r.urdf'
s=open(R).read()
s=re.sub(r'<visual>.*?</visual>','',s,flags=re.S)
s=s.replace('<material name="yellow">','<mujoco><compiler fusestatic="false" discardvisual="true"/></mujoco><material name="yellow">',1)
def build(extra,lim):
    sp=mujoco.MjSpec.from_string(s)
    sp.option.timestep=0.001
    sp.option.cone=mujoco.mjtCone.mjCONE_ELLIPTIC; sp.option.impratio=10
    w=sp.worldbody
    w.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE,size=[5,5,.1],friction=[.9,.005,.0001])
    b=sp.body('base_link'); b.add_freejoint()
    b.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX,size=[.05,.03,.01],pos=[0,0,.01],mass=extra,contype=0,conaffinity=0)
    for j in sp.joints:
        if j.type==mujoco.mjtJoint.mjJNT_HINGE:
            j.armature=0.005; j.actfrclimited=0
            a=sp.add_actuator(name=j.name,target=j.name,trntype=mujoco.mjtTrn.mjTRN_JOINT)
            a.set_to_position(kp=20,kv=.5); a.forcerange=[-lim,lim]; a.forcelimited=1
    for g in sp.geoms:
        if g.type!=mujoco.mjtGeom.mjGEOM_PLANE: g.conaffinity=0
    return sp.compile()
legs=['front_left','front_right','rear_left','rear_right']
L1=np.hypot(.01382,.10742)*.8;a1=np.arctan2(.01382,.10742);L2=.0932
def ik(x,z):  # foot rel. to hip pitch joint, z down positive
    d=np.hypot(x,z);d=min(d,L1+L2-1e-4)
    c=(d*d-L1**2-L2**2)/(2*L1*L2);k=-np.arccos(np.clip(c,-1,1)) # bend relative straight
    ph=np.arctan2(-x,z)   # rotation about +y moves foot to -x
    be=np.arctan2(L2*np.sin(-k),L1+L2*np.cos(k))
    th=ph+be
    return th+a1, k-a1  # approx offsets
def run(extra,lim,mode,H=.16,T=.5,step=.024,lift=.02,dur=10):
    m=build(extra,lim);bi=m.body('base_link').id;f=1+extra/m.body_mass[bi];m.body_mass[bi]*=f;m.body_inertia[bi]*=f;mujoco.mj_setConst(m,mujoco.MjData(m));d=mujoco.MjData(m)
    jid={j:mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,j) for l in legs for j in [l+'_hip_roll',l+'_hip_pitch',l+'_knee']}
    aid={j:mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_ACTUATOR,j) for j in jid}
    def tgt(t):
        o={}
        for i,l in enumerate(legs):
            x=0;z=H
            if mode=='trot' and t>2:
                p=((t-2)/T+(0 if i in(0,3) else .5))%1; r=min(1,(t-2)/2)
                if p<.6: x=step*r*(.5-p/.6)
                else:
                    q=(p-.6)/.4; x=step*r*(-.5+q); z=H-lift*r*np.sin(np.pi*q)
            th,k=ik(x,z);o[l+'_hip_roll']=0.0;o[l+'_hip_pitch']=th;o[l+'_knee']=k
        return o
    d.qpos[2]=H+.0108+.02
    d.qpos[3]=1
    for j,v in tgt(0).items(): d.qpos[m.jnt_qposadr[jid[j]]]=v
    F=[];V=[];fell=False;x0=None
    for n in range(int(dur*1000)):
        for j,v in tgt(d.time).items(): d.ctrl[aid[j]]=v
        mujoco.mj_step(m,d)
        if d.time>4: 
            if x0 is None:x0=d.qpos[0]
            F.append(d.actuator_force.copy());V.append(d.actuator_velocity.copy())
        up=1-2*(d.qpos[4]**2+d.qpos[5]**2)
        if d.time>1 and (up<.7 or d.qpos[2]<.12): fell=True;break
    F=np.array(F);V=np.array(V);M=m.body_mass.sum()
    if len(F)==0: return M,'fell early',d.time
    kg=1/.0980665
    kn=[aid[l+'_knee'] for l in legs];
    rms=lambda q:np.sqrt((F[:,q]**2).mean())*kg
    I=np.abs(F)/1.08*2.5
    return dict(mass=round(M,2),limkgcm=round(lim*kg,1),fell=fell,v=round((d.qpos[0]-x0)/(d.time-4)*1000) if len(F)>500 else None,knee=round(rms(kn),2),knee_max_leg=round(max(rms([k]) for k in kn),2),pitch=round(rms([aid[l+'_hip_pitch'] for l in legs]),2),roll=round(rms([aid[l+'_hip_roll'] for l in legs]),2),meanA=round(I.sum(1).mean(),1),p99A=round(np.percentile(I.sum(1),99),1),z=round(d.qpos[2],3))
if __name__=='__main__':
    print(run(0,1.08,'stand'))
    print(run(0,1.08,'trot'))
