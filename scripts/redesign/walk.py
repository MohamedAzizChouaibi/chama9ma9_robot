import os as _os; _HERE=_os.path.dirname(_os.path.abspath(__file__)); _ROOT=_os.path.dirname(_os.path.dirname(_HERE))  # paths made local
import sys;sys.path.insert(0,_HERE)
from sim import *
SG={'front_left':1,'front_right':-1,'rear_left':1,'rear_right':-1}
def leg_q(x,H,side,lat):
    """lat: foot lateral position outboard of roll axis (m)"""
    D=H-RF+.01075            # roll axis to foot centre height
    y0=.0565; R=np.hypot(D,lat); L=np.sqrt(max(R*R-y0*y0,1e-6))   # length along leg plane
    r=np.arctan2(lat,D)-np.arctan2(y0,L)                          # outward positive
    q1,q2=ik(x,L-.01075)
    return r*side,q1,q2
W0=6.16  # no-load speed rad/s: 0.17 s/60deg at 6 V
# improved walk (28 Dec 2026), found by comparing 38 styles in scripts/sim_test. OLD gives the walk used before
NEW=dict(stride=.05,lift=.022,duty=.7,xoff=-.01,smooth=1.); OLD=dict(stride=.04,lift=.018,duty=.62,xoff=0.,smooth=0.)
def run(H,lim,mode,T=8.,lat=.03,stride=None,per=.6,lift=None,swing=None,kp=25,ret=False,xoff=None,duty=None,smooth=None):
    base=NEW if mode=='trot' else dict(OLD,duty=.80)     # the crawl keeps its earlier settings
    stride,lift,duty,xoff,smooth=[base[k] if v is None else v for k,v in(('stride',stride),('lift',lift),('duty',duty),('xoff',xoff),('smooth',smooth))]
    m=model(lim*KG,kp=kp);d=mujoco.MjData(m)
    d.qpos[2]=H+.0108+.003;d.qpos[3]=1
    if mode=='trot': ph=dict(front_left=0,rear_right=0,front_right=.5,rear_left=.5);du=duty
    else: ph=dict(rear_left=0,front_left=.25,rear_right=.5,front_right=.75);du=duty
    adr=[[m.jnt_qposadr[m.joint(l+'_'+j).id] for j in JN] for l in LEG]
    def tgt(t):
        u=[]
        s=0 if mode in('stand',) else np.clip((t-1.5)/1.0,0,1)
        for l in LEG:
            x=0;z=0
            if mode=='rise': hh=.08+(H-.08)*np.clip((t-1)/2.5,0,1)
            else: hh=H
            sx=0
            if mode in('trot','crawl'):
                p=((t/per)+ph[l])%1
                if p<du: x=stride*(.5-p/du)
                else:
                    q=(p-du)/(1-du);x=stride*(-.5+q-smooth*np.sin(2*np.pi*q)/(2*np.pi));z=lift*.5*(1-np.cos(2*np.pi*q))
                x*=s;z*=s
                if mode=='crawl':  # lean away from the swinging leg
                    b=2*np.pi*(t/per); sx=0
            ly=lat
            if mode=='crawl':
                sw=.024*np.sin(2*np.pi*(t/per+.17))*s; ly=lat+SG[l]*sw
            u+=leg_q(x+xoff+sx,hh-z,SG[l],ly)
        return np.array(u)
    H0=.08 if mode=='rise' else H
    d.qpos[2]=H0+.0108+.003
    u=tgt(0)
    for i,l in enumerate(LEG):
        for k in range(3): d.qpos[adr[i][k]]=u[3*i+k]
    tau=[];tilt=0;hs=[];x0=None
    for n in range(int(T/m.opt.timestep)):
        t=n*m.opt.timestep
        if n%20==0: d.ctrl[:]=tgt(t)     # 50 Hz servo frame
        w=np.abs(d.qvel[6:6+12]); w=np.where(np.sign(d.actuator_force)*d.qvel[6:18]>0,w,0); av=lim*KG*np.clip(1-w/W0,0.02,1); m.actuator_forcerange[:,0]=-av;m.actuator_forcerange[:,1]=av
        mujoco.mj_step(m,d)
        if t>1.0:
            tau.append(d.actuator_force.copy()/KG)
            R=np.zeros(9);mujoco.mju_quat2Mat(R,d.qpos[3:7]);tilt=max(tilt,np.degrees(np.arccos(np.clip(R[8],-1,1))));hs.append(d.qpos[2])
        if x0 is None and t>2.5:x0=d.qpos[0]
        if tilt>45: break
    ta=np.abs(np.array(tau)).reshape(-1,4,3)
    rms=np.sqrt((ta**2).mean(0)).max(0);pk=np.percentile(ta,99,axis=(0,1))
    ok=tilt<20 and hs[-1]>.8*H
    print('%-5s H=%d lim=%4.1f lat=%d | %s tilt %.0f h_end %.0f v %.0f mm/s | rms worst leg roll/pitch/knee %s | p99 %s'%(mode,H*1e3,lim,lat*1e3,'OK  ' if ok else 'FAIL',tilt,hs[-1]*1e3,(d.qpos[0]-(x0 or 0))*1e3/max(T-2.5,.1),rms.round(1),pk.round(1)),flush=True)
    return (m,d)
if __name__=='__main__':
    for lim in (11,8,5.5):
        for H in (.16,.176): run(H,lim,'stand',4)
        run(.17,lim,'rise',6)
        for H in (.16,.176):
            run(H,lim,'trot',lat=.04,per=.6); run(H,lim,'crawl',lat=.045,per=1.6,T=10)
