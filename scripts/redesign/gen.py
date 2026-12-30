import os as _os; _HERE=_os.path.dirname(_os.path.abspath(__file__)); _ROOT=_os.path.dirname(_os.path.dirname(_HERE))  # paths made local
import sys;sys.path.insert(0,_HERE)
from asm import *
import trimesh, fast_simplification
MSH=_HERE+'/output/pkg/meshes/';_os.makedirs(MSH,exist_ok=True);_os.makedirs(_HERE+'/output/pkg/urdf',exist_ok=True)
RHO=1.24e-3; TPU=1.21e-3   # g/mm3
def pmass(m,rho=RHO):       # 3 walls (1.2 mm) + 25 % infill
    s=min(m.volume,m.area*1.2*.9); return rho*(s+.25*(m.volume-s))
STL_SV=55.; DISC=4.
G=lambda n,X:(n,ld(n).apply_transform(X))
mir=np.diag([1.,-1,1,1])
def links(side):
    r={'coxa':[G('L_HindLimb',hind)],'thigh':[G('L_MidLimb',mid),G('L_MidLimbCover',cov)],'shin':[G('L_Wrist',wri)],'foot':[G('Foot',foot)]}
    r['coxa']+=[('servo_roll',G('ref_MG996R',s_roll)[1]),]
    r['thigh']+=[('servo_pitch',G('ref_MG996R',s_pit)[1])]
    r['shin']+=[('servo_knee',G('ref_MG996R',s_kn)[1])]
    d=G('ref_25T_disc',s_pit)[1]; d.apply_translation(PO); r['coxa'].append(('disc',d))
    d=G('ref_25T_disc',s_kn)[1]; d.apply_translation(KN); r['thigh'].append(('disc',d))
    if side=='R':
        for k in r:
            for n,m in r[k]: m.apply_transform(mir); (m.invert() if m.volume<0 else None)
    return r
def inert(parts,extra=()):
    tot=0;c=np.zeros(3);it=[]
    for n,m in parts:
        g=STL_SV if n.startswith('servo') else DISC if n=='disc' else pmass(m,TPU if n=='Foot' else RHO)
        m=m.copy();m.density=g/m.volume; it.append((g,m.center_mass.copy(),m.moment_inertia.copy()))
    for g,p,b in extra:
        b=np.array(b,float);it.append((g,np.array(p,float),np.diag([b[1]**2+b[2]**2,b[0]**2+b[2]**2,b[0]**2+b[1]**2])*g/12))
    tot=sum(i[0] for i in it);c=sum(i[0]*i[1] for i in it)/tot
    I=sum(i[2]+i[0]*(np.dot(i[1]-c,i[1]-c)*np.eye(3)-np.outer(i[1]-c,i[1]-c)) for i in it)
    return tot*1e-3,c*1e-3,I*1e-9
# electronics assumptions: (g, position mm, box mm) in base frame
EL=[(130,(-20,0,2),(105,34,24)),(60,(35,10,-8),(65,55,20)),(80,(20,-30,-8),(60,25,20)),(100,(0,0,-10),(144,60,10)),(60,(0,0,-9),(184,100,60))]
EFF=1.08; VEL=6.16
f=lambda v:' '.join('%.6g'%(0 if abs(x)<1e-9 else x) for x in v)
def inertial(t): 
    m,c,I=t; return f'    <inertial>\n      <origin xyz="{f(c)}" rpy="0 0 0"/>\n      <mass value="{m:.5f}"/>\n      <inertia ixx="{I[0,0]:.4e}" ixy="{I[0,1]:.4e}" ixz="{I[0,2]:.4e}" iyy="{I[1,1]:.4e}" iyz="{I[1,2]:.4e}" izz="{I[2,2]:.4e}"/>\n    </inertial>\n'
def vis(name,mat): return f'    <visual>\n      <geometry><mesh filename="@@{name}.stl"/></geometry>\n      <material name="{mat}"/>\n    </visual>\n'
def colb(b,p,rpy=(0,0,0)): return f'    <collision>\n      <origin xyz="{f(np.array(p)/1e3)}" rpy="{f(rpy)}"/>\n      <geometry><box size="{f(np.array(b)/1e3)}"/></geometry>\n    </collision>\n'
def save(name,parts):
    m=trimesh.util.concatenate([x for _,x in parts]);
    if len(m.faces)>30000: 
        v,fc=fast_simplification.simplify(m.vertices.astype(np.float32),m.faces,target_count=20000); m=trimesh.Trimesh(v,fc)
    m=m.copy();m.apply_scale(1e-3);m.export(MSH+name+'.stl')
out='<?xml version="1.0"?>\n<!-- SpotMicro v2 refitted for 12 x MG996R (180 deg) servos. Units: m, kg, rad. X forward, Y left, Z up. -->\n<robot name="spotmicro_mg996r">\n'
for n,c in (('yellow','0.93 0.68 0.15 1'),('dark','0.15 0.15 0.17 1'),('servo','0.1 0.3 0.65 1'),('rubber','0.05 0.05 0.05 1')): out+=f'  <material name="{n}"><color rgba="{c}"/></material>\n'
B=[G(n,X) for n,X in F]
dk=[p for p in B if 'Shoulder' in p[0] or 'Chassis' in p[0]];yl=[p for p in B if p not in dk]
dsc=[]
for X in(XF,XR):
    for s in(1,-1):
        d=G('ref_25T_disc',s_roll)[1]
        if s<0:d.apply_transform(mir);d.invert()
        d.apply_translation([X,s*YR,0]);dsc.append(('disc',d))
save('base_frame',dk+dsc);save('base_covers',yl)
tb=inert(dk+yl+dsc,EL)
out+='  <link name="base_link">\n'+inertial(tb)+vis('base_frame','dark')+vis('base_covers','yellow')
# fr/rear yaw plates and central body
out+=colb((180-BODY_CUT,114,76),(0,0,-9))+colb((90,114,70),(150-H_,0,-9))+colb((32,114,68),(-131+H_,0,-9))
out+='  </link>\n'
M_={'base':tb[0]}
LIM={'roll':(-.785,.785),'pitch':(-1.047,2.094),'knee':(-2.27,.35)}
def joint(n,p,c,xyz,ax,l): return f'  <joint name="{n}" type="revolute">\n    <parent link="{p}"/>\n    <child link="{c}"/>\n    <origin xyz="{f(np.array(xyz)/1e3)}" rpy="0 0 0"/>\n    <axis xyz="{ax}"/>\n    <limit lower="{l[0]}" upper="{l[1]}" effort="{EFF}" velocity="{VEL}"/>\n    <dynamics damping="0.02" friction="0.03"/>\n  </joint>\n'
for side in 'LR':
    r=links(side);s=1 if side=='L' else -1
    for k,mat in(('coxa','dark'),('thigh','yellow'),('shin','dark'),('foot','rubber')):
        save(f'{side}_{k}',[p for p in r[k] if not p[0].startswith('servo')])
        sv=[p for p in r[k] if p[0].startswith('servo')]
        if sv: save(f'{side}_{k}_servo',sv)
    I={k:inert(v) for k,v in r.items()}
    M_.update({k:I[k][0] for k in I})
    for fr,X in(('front',XF),('rear',XR)):
        p=f"{fr}_{'left' if s>0 else 'right'}"
        out+=joint(p+'_hip_roll','base_link',p+'_coxa',(X,s*YR,0),'1 0 0',LIM['roll'])
        out+=f'  <link name="{p}_coxa">\n'+inertial(I['coxa'])+vis(side+'_coxa','dark')+vis(side+'_coxa_servo','servo')+colb((40,36,56),(-2,s*8.5,-10.75))+'  </link>\n'
        out+=joint(p+'_hip_pitch',p+'_coxa',p+'_thigh',PO*[1,s,1],'0 1 0',LIM['pitch'])
        out+=f'  <link name="{p}_thigh">\n'+inertial(I['thigh'])+vis(side+'_thigh','yellow')+vis(side+'_thigh_servo','servo')+colb((27,34,104*K),(1.5,s*29,-34*K))+'  </link>\n'
        out+=joint(p+'_knee',p+'_thigh',p+'_shin',KN*[1,s,1],'0 1 0',LIM['knee'])
        out+=f'  <link name="{p}_shin">\n'+inertial(I['shin'])+vis(side+'_shin','dark')+vis(side+'_shin_servo','servo')+colb((25,33,50),(-2.5,s*4,-8))+colb((14,18,60*K),(6,0,-68*K))+'  </link>\n'
        out+=f'  <joint name="{p}_ankle" type="fixed">\n    <parent link="{p}_shin"/>\n    <child link="{p}_foot"/>\n    <origin xyz="{f(FT/1e3)}" rpy="0 0 0"/>\n  </joint>\n'
        q=[(n,m) for n,m in r['foot']]
        out+=f'  <link name="{p}_foot">\n'+inertial(tuple([I['foot'][0],I['foot'][1]-FT/1e3,I['foot'][2]]))+f'    <visual>\n      <origin xyz="{f(-FT/1e3)}" rpy="0 0 0"/>\n      <geometry><mesh filename="@@{side}_foot.stl"/></geometry>\n      <material name="rubber"/>\n    </visual>\n    <collision>\n      <origin xyz="0 0 0" rpy="1.570796 0 0"/>\n      <geometry><cylinder radius="0.0192" length="0.02"/></geometry>\n    </collision>\n'+'  </link>\n'
out+='</robot>\n'
open(_HERE+'/output/pkg/urdf/spotmicro_mg996r.urdf','w').write(out.replace('@@','../meshes/'))
open(_HERE+'/output/pkg/urdf/spotmicro_mg996r_ros.urdf','w').write(out.replace('@@','package://spotmicro_mg996r_description/meshes/'))
tot=M_['base']+4*sum(M_[k] for k in('coxa','thigh','shin','foot'))
print({k:round(v,4) for k,v in M_.items()},'TOTAL',round(tot,3),'electronics g',sum(e[0] for e in EL),'printed g',round(tot*1000-sum(e[0] for e in EL)-12*(STL_SV+DISC)))
