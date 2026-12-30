"""Physics test (MuJoCo) of the robot alone, with the LiDAR, with the ALVE-X arm, and with both.
Servo faults follow the earlier test program: gear play, deadband, delay, 0.44 deg steps, weak copies, horn errors, floor grip.
Uses the models in simulation/ and scripts/redesign/source_arm.urdf.   python robot_test.py   prints the tables and writes results.json"""
import sys,os; sys.dont_write_bytecode=True
H_=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,H_+'/../redesign')
import numpy as np,mujoco,re,xml.etree.ElementTree as ET
from sim import src,KG,LEG,JN
from walk import leg_q,W0
R_=H_+'/../..'; SG=dict(front_left=1,front_right=-1,rear_left=1,rear_right=-1)
LN=[l+'_'+j for l in LEG for j in JN]; AN=['joint_%d'%i for i in range(1,7)]
Z2=.0388; AX,AXL=.006,.034          # top of the arm plate; arm centre alone / with the LiDAR behind it
FOLD=(0,45,62,0,20,0); WORK=(0,15,20,0,25,0)
# weights in kg: stage 1 robot is 1.983 (drawing gives 1.878); Raspberry Pi and camera come with the LiDAR
CASES=dict(alone=dict(),lidar=dict(lidar=1),arm=dict(arm=1),both=dict(arm=1,lidar=1))
GOOD=dict(play=1.,db=.45,delay=.02,step=.44); TYP=dict(play=2.,db=.9,delay=.04,step=.44); WORN=dict(play=4.,db=1.8,delay=.06,step=.44)
BASE=dict(arm=0,lidar=0,pose=FOLD,play=0.,db=0.,delay=0.,step=0.,stall=11.,per=.6,H=.176,stride=.04,lift=.018,duty=.62,lat=.04,xoff=0.,yoff=0.,
          mode='trot',model='zone',dt=0.,fr=.6,seed=None,T=10.,load=0.,rec=0,smooth=0.,crawl=.024)
OLD=dict(); NEW=dict(smooth=1.,xoff=-.01,stride=.05,lift=.022,duty=.7)      # earlier walk; improved walk found by comparing 38 styles
PRINT=.4470          # printed / solid weight of the arm (3 walls, 25% infill), from scripts/back_mount/arm_weight.py
AX_=ET.parse(H_+'/../redesign/source_arm.urdf').getroot(); f3=lambda t:[float(x) for x in t.split()]
def rpy(r): a,b,c=r; ca,sa,cb,sb,cc,sc=np.cos(a),np.sin(a),np.cos(b),np.sin(b),np.cos(c),np.sin(c); return np.array([[cb*cc,sa*sb*cc-ca*sc,ca*sb*cc+sa*sc],[cb*sc,sa*sb*sc+ca*cc,ca*sb*sc-sa*cc],[-sb,sa*cb,ca*cb]])
MOT=dict(base_link=[((0,0,.03),.055)],link_1=[((0,.0594,.0174),.055)],link_3=[((0,0,0),.055)],link_4=[((0,0,.02),.055)],link_5=[((0,0,0),.055),((0,0,-.03),.014)],link_6=[((0,0,.2),.014)])
def quat(R): q=np.zeros(4); mujoco.mju_mat2Quat(q,np.asarray(R,float).flatten()); return q
def lump(p,name,pos,mass,size,vis=None):
    b=p.add_body(); b.name=name; b.pos=pos; b.mass=mass; b.ipos=[0,0,0]; x,y,z=size; b.inertia=np.array([y*y+z*z,x*x+z*z,x*x+y*y])*mass/12; b.explicitinertial=1; return b
def build(c,vis=False):
    s=src
    if vis:
        s=open(R_+'/simulation/spotmicro_mg996r_description/urdf/spotmicro_mg996r.urdf').read().replace('../meshes/',os.path.abspath(R_+'/simulation/spotmicro_mg996r_description/meshes')+'/')
        s=s.replace('<robot name="spotmicro_mg996r">','<robot name="spotmicro_mg996r"><mujoco><compiler fusestatic="false" discardvisual="false" strippath="false"/></mujoco>')
    sp=mujoco.MjSpec.from_string(s); G=mujoco.mjtGeom; base=sp.body('base_link'); base.add_freejoint()
    g=sp.worldbody.add_geom(); g.type=G.mjGEOM_PLANE; g.size=[20,20,.1]; g.friction=[c['fr'],.005,.0001]; g.priority=1; g.name='floor'
    if vis:
        g.rgba=[.80,.82,.85,1]
        for i in range(-6,16): q=sp.worldbody.add_geom(); q.type=G.mjGEOM_BOX; q.size=[.0012 if i%5 else .003,.45,.0002]; q.pos=[.1*i,0,.0002]; q.rgba=[.45,.48,.52,1]; q.contype=0; q.conaffinity=0   # lines every 10 cm
        for px,py in((-.6,-1.6),(1.4,-1.2)): l=sp.worldbody.add_light(); l.pos=[px,py,2.2]; l.dir=[-px*.3+.1,-py*.6,-1.8]; l.diffuse=[.55,.55,.55]; l.specular=[.1,.1,.1]; l.castshadow=py<-1.5
    lump(base,'electronics',[0,0,-.01],.105,(.1,.06,.03)); names=list(LN)
    if c['lidar'] or c['arm']: lump(base,'mount',[.0115,0,.0285],.037,(.127,.048,.01))
    if c['lidar']:
        x=-.079 if c['arm'] else .005
        lump(base,'pi',[0,0,-.01],.085,(.085,.056,.02)); lump(base,'lidar_plate',[x+(.01 if c['arm'] else -.01),0,.0363],.016,(.08,.06,.005)); b=lump(base,'lidar',[x,0,Z2+.0206],.110,(.0556,.0556,.0413))
        if vis:
            for t,sz,zz,rg in((G.mjGEOM_BOX,[.0278,.0278,.0115],-.0091,[.03,.03,.035,1]),(G.mjGEOM_CYLINDER,[.024,.009,0],.0116,[.08,.08,.09,1])): g=b.add_geom(); g.type=t; g.size=sz; g.pos=[0,0,zz]; g.rgba=rg; g.contype=0; g.conaffinity=0; g.mass=0
    if c['arm']:
        k=PRINT; ax=AXL if c['lidar'] else AX; lump(base,'arm_plate',[ax,0,.0363],.045,(.12,.12,.005)); B={}
        J={j.find('child').get('link'):j for j in AX_.findall('joint')}
        for l in AX_.findall('link'):
            n=l.get('name'); i=l.find('inertial'); f=i.find('inertia'); j=J.get(n)
            if j is None: b=base.add_body(); b.pos=[ax,0,Z2]; b.quat=quat([[0,-1,0],[1,0,0],[0,0,1]])
            else:
                o=j.find('origin'); b=B[j.find('parent').get('link')].add_body(); b.pos=f3(o.get('xyz')); b.quat=quat(rpy(f3(o.get('rpy'))))
                if j.get('name') in AN:
                    h=b.add_joint(); h.name=j.get('name'); h.type=mujoco.mjtJoint.mjJNT_HINGE; h.axis=f3(j.find('axis').get('xyz')); h.frictionloss=.03; h.damping=[.02,0,0] if np.ndim(h.damping) else .02; names.append(h.name)
            b.name='arm_'+n; B[n]=b; b.mass=float(i.find('mass').get('value'))*k; b.ipos=f3(i.find('origin').get('xyz')); b.fullinertia=[float(f.get(a))*k for a in('ixx','iyy','izz','ixy','ixz','iyz')]; b.explicitinertial=1
            for q,(p,ms) in enumerate(MOT.get(n,())): lump(b,'m_%s%d'%(n,q),p,ms,(.04,.04,.02))
            if vis:
                me=sp.add_mesh(); me.name='arm_'+n; me.file=os.path.abspath(R_+'/simulation/spotmicro_mg996r_description/meshes/arm_%s.stl'%n); g=b.add_geom(); g.type=G.mjGEOM_MESH; g.meshname='arm_'+n; g.contype=0; g.conaffinity=0; g.mass=0; g.rgba=[.93,.62,.05,1] if n in('link_2','link_4','link_6') else [.09,.09,.1,1]
        t=B['link_6'].add_site(); t.name='tip'; t.pos=[0,.006,.285]
        if c['load']: lump(B['link_6'],'load',[0,.006,.275],c['load'],(.03,.03,.03))
    for n in names:
        a=sp.add_actuator(); a.name=n; a.target=n; a.trntype=mujoco.mjtTrn.mjTRN_JOINT; a.set_to_position(kp=25.,kv=.35); a.forcelimited=1; a.forcerange=[-1,1]; sp.joint(n).armature=.004
    if c['model']!='zone' and c['play']>0:                     # real hinge with free travel
        for b in sp.bodies:
            for jt in list(b.joints):
                if jt.name in names: p=b.add_joint(); p.name=jt.name+'_play'; p.type=mujoco.mjtJoint.mjJNT_HINGE; p.axis=jt.axis; p.pos=jt.pos; h=c['play']/2; h=h if sp.compiler.degree else np.radians(h); p.range=[-h,h]; p.limited=1; p.armature=.0002; p.solref_limit=[.002,1]
    sp.option.timestep=c['dt'] or (.001 if c['model']=='zone' else .0005)
    return sp.compile(),names
def run(cfg):
    c={**BASE,**cfg}; rng=np.random.default_rng(c['seed']); no=c['seed'] is not None
    nA=6 if c['arm'] else 0; n_=12+nA; off=np.zeros(n_); sk=np.ones(n_); ph0=0.; delay=c['delay']
    if no: off=np.radians(rng.normal(0,1.,18))[:n_]; sk=rng.uniform(.9,1.,18)[:n_]; ph0=rng.uniform(); delay*=rng.uniform(.75,1.25); c['fr']*=rng.uniform(.8,1.1)
    m,N=build(c); d=mujoco.MjData(m); jt=[m.joint(n).id for n in N]; qa=m.jnt_qposadr[jt]; va=m.jnt_dofadr[jt]; pj=c['model']!='zone' and c['play']>0
    if pj: pi=[m.joint(n+'_play').id for n in N]; pa=m.jnt_qposadr[pi]; pv=m.jnt_dofadr[pi]
    ph,du=(dict(rear_left=0,front_left=.25,rear_right=.5,front_right=.75),max(c['duty'],.8)) if c['mode']=='crawl' else (dict(front_left=0,rear_right=0,front_right=.5,rear_left=.5),c['duty'])
    st=np.radians(c['step']); H=c['H']; per=c['per']; walk=c['mode'] in('trot','crawl')
    def tgt(t):
        s=np.clip(t-1.5,0,1) if walk else 0.; u=[]
        for l in LEG:
            x=z=0.
            if walk:
                p=(t/per+ph[l]+ph0)%1
                if p<du: x=c['stride']*(.5-p/du)
                else:
                    q=(p-du)/(1-du); x=c['stride']*(-.5+(q-np.sin(2*np.pi*q)/(2*np.pi)*c['smooth'])); z=c['lift']*.5*(1-np.cos(2*np.pi*q))
            ly=c['lat']+(SG[l]*c['crawl']*np.sin(2*np.pi*(t/per+ph0+.17))*s if c['mode']=='crawl' else 0)
            u+=leg_q(x*s+c['xoff'],H-z*s,SG[l],ly)
        if nA:
            a=np.array(c['pose'],float)
            if c['mode']=='armmove': r=np.clip(t-1.5,0,1); a=a+r*np.array([60*np.sin(2*np.pi*(t-1.5)/4),-15+15*np.cos(2*np.pi*(t-1.5)/4),0,0,0,0])
            u+=list(np.radians(a))
        u=np.array(u); return np.round(u/st)*st if st else u
    dz=np.radians((c['play']+c['db'])/2 if c['model']=='zone' else c['db']/2); lim=c['stall']*sk*KG
    if nA: lim[17]*=1.8/11
    d.qpos[2]=H+.0108+.003; d.qpos[3]=1; d.qpos[qa]=tgt(0)+off; dt=m.opt.timestep; ev=int(round(.02/dt)); sm=int(round(.002/dt)); buf=[]; act=np.arange(n_); L={k:[] for k in('w','tilt','tau','v','err','pos','tip','q','sl')}; fr=[]; fall=False; ts=m.site('tip').id if nA else None
    fg=[g for g in range(m.ngeom) if 'foot' in m.body(m.geom_bodyid[g]).name and m.geom_contype[g]]; rk=int(round(1/c['rec']/dt)) if c['rec'] else 0
    for n in range(int(c['T']/dt)):
        t=n*dt
        if rk and n%rk==0: fr.append(np.r_[d.qpos[:7],d.qpos[qa]+(d.qpos[pa] if pj else 0)])
        if n%ev==0: buf.append((t,tgt(t)+off))
        while len(buf)>1 and buf[1][0]<=t-delay: buf.pop(0)
        cmd=buf[0][1]; q=d.qpos[qa]; e=cmd-q-(d.qpos[pa] if pj and c['model']=='inside' else 0); d.ctrl[:]=q+np.sign(e)*np.maximum(np.abs(e)-dz,0)
        v=d.qvel[va]; f=d.actuator_force; av=lim*np.where(f*v>0,np.clip(1-np.abs(v)/W0,.02,1),1); m.actuator_forcerange[:,0]=-av; m.actuator_forcerange[:,1]=av
        mujoco.mj_step(m,d)
        w,x,y,z=d.qpos[3:7]; tl=np.degrees(np.arccos(np.clip(1-2*(x*x+y*y),-1,1)))
        if tl>45 or d.qpos[2]<.6*H or not np.isfinite(tl): fall=True; break
        if t>=3 and n%sm==0:
            tot=d.qpos[qa]+(d.qpos[pa] if pj else 0); L['w'].append(d.qvel[3:6].copy()); L['tilt'].append(tl); L['tau'].append(np.abs(f)/KG); L['v'].append(np.abs(v)); L['err'].append(cmd-tot); L['pos'].append(np.r_[d.qpos[:3],np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))]); L['q'].append(tot)
            if nA:
                R=d.xmat[m.body('base_link').id].reshape(3,3); L['tip'].append(np.r_[d.site_xpos[ts],R.T@(d.site_xpos[ts]-d.qpos[:3])])
    out=dict(mass=float(m.body_mass.sum()),fall=fall)
    if c['rec']: out['frames']=np.array(fr)
    if fall: return {**out,'ok':False,'tfall':t}
    A={k:np.array(v) for k,v in L.items() if v}; D=c['T']-3; w=np.degrees(A['w'][:,:2]); F=np.fft.rfft(w-w.mean(0),axis=0); fq=np.fft.rfftfreq(len(w),.002); hp=np.fft.irfft(F*(fq>8)[:,None],len(w),axis=0)
    mv=A['pos'][-1]-A['pos'][0]; tq=A['tau'][:,:12].reshape(-1,4,3); stall=c['stall']
    out.update(ok=bool(A['tilt'].max()<20 and A['pos'][-1,2]>.8*H),speed=mv[0]*1e3/D,drift=float(np.degrees(np.unwrap(A['pos'][:,3])[-1]-A['pos'][0,3])),shake=float(np.sqrt((w**2).sum(1).mean())),buzz=float(np.sqrt((hp**2).sum(1).mean())),tilt=float(A['tilt'].max()),bounce=float(np.percentile(A['pos'][:,2],99)-np.percentile(A['pos'][:,2],1))*1e3,
        knee=float(np.sqrt((tq**2).mean(0))[:,2].max()),amps=float(A['tau'].sum(1).mean()/11*2.5),sat=float((A['tau'][:,:12]>.9*stall).any(1).mean()*100),lag=float(np.degrees(np.sqrt((A['err'][:,:12]**2).mean()))),still=float(np.degrees(np.ptp(A['q'][-1500:,:12],axis=0).max())),wmax=float(np.percentile(A['v'][:,:12],99.5)/W0*100))
    if nA: tp=A['tip']; out.update(tip=float(np.linalg.norm(np.ptp(tp[:,3:],axis=0))*1e3),shoulder=float(np.sqrt((A['tau'][:,13]**2).mean())),elbow=float(np.sqrt((A['tau'][:,14]**2).mean())),shmax=float(np.percentile(A['tau'][:,12:16],99.5)))
    return out
def table(title,rows,keys,pool,seeds=12,s0=0):
    jobs=[dict(c,seed=s) for _,c in rows for s in range(s0,s0+seeds)]; res=pool.map(run,jobs,chunksize=1); O={}
    print('\n== %s (%d random robots each)'%(title,seeds)); print('%-26s %5s %6s '%('case','kg','ok')+' '.join('%11s'%k for k in keys))
    for i,(lab,_) in enumerate(rows):
        r=res[i*seeds:(i+1)*seeds]; ok=[x for x in r if x['ok']]; nf=[x for x in r if not x['fall']]; O[lab]=dict(ok=len(ok),n=seeds,mass=r[0]['mass'],**{k:(float(np.mean([x[k] for x in nf])),float(np.std([x[k] for x in nf]))) for k in keys if nf and k in nf[0]})
        print('%-26s %5.2f %3d/%-2d '%(lab,r[0]['mass'],len(ok),seeds)+' '.join('%11s'%('%.1f+-%.1f'%O[lab][k] if k in O[lab] else '-') for k in keys),flush=True)
    return O
def full():
    """All numbers used in the documents, saved in results.json"""
    import json; from multiprocessing import Pool
    os.environ.setdefault('OMP_NUM_THREADS','1'); K=('speed','shake','tilt','knee','sat','amps'); I=dict(model='inside'); O={}
    with Pool(max(1,(os.cpu_count() or 2)-3)) as P:
        for g,y,L in(('earlier',OLD,(11.,8.)),('improved',NEW,(11.,9.4,8.,7.,5.5))):
            for st in L:
                for lab,x in(('A',TYP),('B',{**TYP,**I})): O['%s %g %s'%(g,st,lab)]=table('%s WALK, %g kg.cm motors, gear play model %s'%(g.upper(),st,lab),[(k,{**c,**x,**y,'stall':st,'T':8.}) for k,c in CASES.items()],K,P,8,1000)
    json.dump(O,open(H_+'/results.json','w'),indent=1)
if __name__=='__main__': full()
