"""Filament and motor load for each look. Same print recipe as the project (gen.py): 3 walls (1.2 mm), 25 % infill, PLA 1.24, TPU 1.21 g/cm3.
Run designs.py for A to G first: it writes parts_A.json ... Static estimate only, no walking simulation."""
import json,os,numpy as np
H=os.path.dirname(os.path.abspath(__file__));R=H+'/../3d_print/'
def stl(f):
    b=open(f,'rb').read();n=int.from_bytes(b[80:84],'little')
    if len(b)==84+50*n: t=np.frombuffer(b,np.dtype([('n','<3f4'),('v','<9f4'),('a','<u2')]),n,84)['v'].reshape(-1,3,3).astype(float)
    else: t=np.array([l.split()[1:4] for l in b.decode('ascii').splitlines() if l.strip().startswith('vertex')],float).reshape(-1,3,3)   # text STL
    c=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]);return abs(np.einsum('ij,ij->i',t[:,0],np.cross(t[:,1],t[:,2])).sum())/6,np.linalg.norm(c,axis=1).sum()/2
def g(v,a,rho=1.24e-3): s=min(v,a*1.2*.9);return rho*(s+.25*(v-s))
M,U=R+'stl_modified/',R+'stl_unchanged/'
keep=[(M+s+n+'_MG996R.stl',2) for s in('L_','R_') for n in('HindLimb','MidLimb','Wrist')]+[(M+'F_O_Shoulder_MG996R.stl',1),(M+'B_I_Shoulder_MG996R.stl',1),(U+'F_I_Shoulder_v2.0.stl',1),(U+'B_O_Shoulder_v2.0.stl',1),(M+'Chassis_Side_80.stl',2),(M+'Chassis_Baseplate_80.stl',1)]
old=[(M+s+'MidLimbCover_MG996R.stl',2) for s in('L_','R_')]+[(M+'Cover_Top_80.stl',1),(M+'Cover_Bottom_80.stl',1),(U+'Head_RPiCam_v2.0.stl',1),(U+'Butt_Empty_v2.0.stl',1)]
S=lambda L:sum(q*g(*stl(f)) for f,q in L)
WR=S([(M+s+'Wrist_MG996R.stl',2) for s in('L_','R_')])
K,O,F=S(keep),S(old),4*g(*stl(U+'Foot_v2.0.stl'),1.21e-3)
MOUNT=20.; WASTE=.15
print('structure kept %.0f g | current shells %.0f g | feet TPU %.0f g | current robot printed %.0f g'%(K,O,F,K+O+F))
A=np.array([.01382,-.10742])*.8;l1=np.hypot(*A);a0=np.arctan2(A[0],-A[1]);l2=.0932;RF=.0192
def ik(x,h):
    d=np.hypot(x,h);be=np.arccos((l1**2+d*d-l2**2)/(2*l1*d));return -(np.arctan2(x,h)-be-a0)
def knee(W,Hh=.176,lat=.04):
    D=Hh-RF+.01075;L=np.sqrt(D*D+lat*lat-.0565**2);r=np.arctan2(lat,D)-np.arctan2(.0565,L);o=[]
    for x in np.linspace(-.02,.02,9): q=ik(x,L-.01075);o.append(W*.5*100*abs(x-(A[0]*np.cos(q)+A[1]*np.sin(q))))
    return max(o),np.degrees(r)
def row(n,sh,extra=0.):
    k0=K-(WR if n[:1] in 'EFG' else 0); pla=k0+sh+extra; t1=1983-O-K+pla; t3=2218-O-K+pla; k,ro=knee(t3/1e3)
    print('%-9s shells %3.0f g | PLA %3.0f g = %3.0f m, with 15%% waste %3.0f g | robot %4.0f g basic, %4.0f g full (%+.1f%%) | knee, two legs down: %.1f kg.cm = %.0f%% of 11, %.0f%% of 8'%(n,sh+extra,pla,pla/1.24e-3/(np.pi*.875**2)/1e3,pla*(1+WASTE),t1,t3,(t3/2218-1)*100,k,k/11*100,k/8*100)); return ro
ro=row('current',O)
for d,n in zip('ABCDEFG',('Vector','Isogrid','Capsule','Field','Stride','Ranger','Forge')):
    if not os.path.exists(H+'/parts_%s.json'%d): continue
    j=json.load(open(H+'/parts_%s.json'%d)); sh=sum(g(v*1e3,j['area'][k])*(4 if k in('new_shin','hip_drum','hip_cap') else 2 if k.endswith(('_cover','_panel')) else 1) for k,v in j['vol'].items() if k not in j['notprint'])
    row(d+' '+n,sh,MOUNT); b=max(j['box'].items(),key=lambda t:max(t[1])); print('          biggest part',b)
print('hip lean while walking about %.0f deg'%ro)
print('--- grams per colour (no waste)')
LIMB_G=S([(M+s+'MidLimb_MG996R.stl',2) for s in('L_','R_')])
for d,n,C in(('E','Stride',{'blue':('body','head','rear','front_cover','rear_cover','front_panel','rear_panel','saddle_cap','LIMB')}),('F','Ranger',{'white':('body','head','rear','arm_saddle','hip_drum'),'orange':('front_cover','rear_cover','front_panel','rear_panel','saddle_cap','LIMB')}),('G','Forge',{'orange':('body','head','rear','front_cover','rear_cover','front_panel','rear_panel','saddle_cap','LIMB')})):
    j=json.load(open(H+'/parts_%s.json'%d)); m={k:g(v*1e3,j['area'][k])*(4 if k in('new_shin','hip_drum','hip_cap') else 2 if k.endswith(('_cover','_panel')) else 1) for k,v in j['vol'].items() if k not in j['notprint']}; m['LIMB']=LIMB_G
    tot=K-WR+sum(m.values())-LIMB_G+MOUNT; q={c:sum(m[k] for k in ks) for c,ks in C.items()}; q['black']=tot-sum(q.values()); print(d,n,{c:round(v) for c,v in q.items()},'total',round(tot),'| arm saddle',round(m['arm_saddle']+m['saddle_cap']))

print('--- industrial series (pro.py)')
PLATE=g(18838.,12146.)
for d,n,C in(('S','Silver',{'silver':('hull_top','thigh_shell','knee_cover','new_shin','LIMB'),'dark grey':('hull_low',)}),('Y','Yellow',{'yellow':('hull_top','thigh_shell')})):
    if not os.path.exists(H+'/parts_%s.json'%d): continue
    j=json.load(open(H+'/parts_%s.json'%d)); m={k:j['mult'].get(k,1)*g(v*1e3,j['area'][k],1.21e-3 if k=='new_foot' else 1.24e-3) for k,v in j['vol'].items() if k not in j['notprint']}; tpu=m.pop('new_foot'); m['LIMB']=LIMB_G
    tot=K-WR+sum(m.values())-LIMB_G+MOUNT+PLATE; q={c:sum(m[k] for k in ks) for c,ks in C.items()}; q['black']=tot-sum(q.values())
    print(d,n,'PLA %.0f g = %.0f m | with 15%% waste %.0f g | feet TPU %.0f g | arm plate %.0f g'%(tot,tot/1.24e-3/(np.pi*.875**2)/1e3,tot*(1+WASTE),tpu,PLATE),{c:round(v) for c,v in q.items()},'| each part',{k:round(v) for k,v in m.items()},'| boxes',{k:v for k,v in j['box'].items() if max(v)>200})
print('--- slim series (slim.py): knee motor in the thigh; new thigh and calf replace MidLimb, its cover and Wrist')
for d,n,C in(('S','Silver',{'silver':('hull_top','thigh_cover','new_shin'),'dark grey':('hull_low','thigh_shell','hub_cap','roll_cap')}),('Y','Yellow',{'yellow':('hull_top','thigh_cover')})):
    if not os.path.exists(H+'/parts_slim_%s.json'%d): continue
    j=json.load(open(H+'/parts_slim_%s.json'%d)); m={k:j['mult'].get(k,1)*g(v*1e3,j['area'][k],1.21e-3 if k=='new_foot' else 1.24e-3) for k,v in j['vol'].items() if k not in j['notprint']}; tpu=m.pop('new_foot')
    tot=K-WR-LIMB_G+sum(m.values())+MOUNT+PLATE; q={c:sum(m[k] for k in ks) for c,ks in C.items()}; q['black']=tot-sum(q.values())
    print(d,n,'PLA %.0f g = %.0f m | with 15%% waste %.0f g | feet TPU %.0f g'%(tot,tot/1.24e-3/(np.pi*.875**2)/1e3,tot*(1+WASTE),tpu),{c:round(v) for c,v in q.items()},'| parts',{k:round(v) for k,v in m.items()},'| box',j['box']['hull_top'],'thigh',j['box']['thigh_shell'],'calf',j['box']['new_shin'])
print('--- leg styles (legs.py), yellow body')
for k,n,Q in((1,'Spot',()),(2,'Unitree',('new_shin',)),(3,'ANYmal',()),(4,'Slotted',('new_shin',))):
    if not os.path.exists(H+'/parts_leg_Y%d.json'%k): continue
    j=json.load(open(H+'/parts_leg_Y%d.json'%k)); m={q:j['mult'].get(q,1)*g(v*1e3,j['area'][q],1.21e-3 if q=='new_foot' else 1.24e-3) for q,v in j['vol'].items() if q not in j['notprint'] and q!='tube'}; tpu=m.pop('new_foot')
    tot=K-WR-LIMB_G+sum(m.values())+MOUNT+PLATE; y=sum(m[q] for q in('hull_top','thigh_cover')+Q)
    print(k,n,'PLA %.0f g = %.0f m | yellow %.0f black %.0f | with 15%% waste %.0f g | feet TPU %.0f g'%(tot,tot/1.24e-3/(np.pi*.875**2)/1e3,y,tot-y,tot*(1+WASTE),tpu),{q:round(v) for q,v in m.items()})
