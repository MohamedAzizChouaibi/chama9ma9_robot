"""Makes the robot models with the back mount, LiDAR and ALVE-X arm from the plain robot model.
Needs: numpy, and the arm folder only if the arm meshes are not in simulation/ yet   python gen_addons.py [arm folder]
Order: build.py, gen.py (plain robot), scripts/back_mount/build.py (mount meshes), then this."""
import os,re,sys,glob,shutil,xml.etree.ElementTree as ET
H=os.path.dirname(os.path.abspath(__file__)); R=os.path.dirname(os.path.dirname(H)); D=R+'/simulation/spotmicro_mg996r_description/'
ARM=sys.argv[1] if len(sys.argv)>1 else '/home/shuayb/dia/ALVE-X ROBOT ARM'; U=ARM+'/ALVE-XXX ROBOT ARM urdf FINAL/'; KEEP=H+'/source_arm.urdf'
Z2=.0388; AX,AXL,LXR,LXC=.006,.034,-.079,.005      # top of the add-on plates; arm alone / arm with LiDAR; LiDAR behind the arm / LiDAR alone
PRINT=.4470                                         # printed weight / solid weight of the arm (3 walls, 25% infill), from scripts/back_mount/arm_weight.py
if os.path.isdir(U):
    shutil.copyfile(glob.glob(U+'urdf/*.urdf')[0],KEEP)
    for f in glob.glob(U+'meshes/*.STL'): shutil.copyfile(f,D+'meshes/arm_'+os.path.basename(f)[:-4]+'.stl')
MOT=dict(base_link=.055,link_1=.055,link_3=.055,link_4=.055,link_5=.069,link_6=.014)      # assumed motors, kg
POS=dict(base_link=(0,0,.03),link_1=(0,.0594,.0174),link_3=(0,0,0),link_4=(0,0,.02),link_5=(0,0,-.0061),link_6=(0,0,.2))
f=lambda v:' '.join('%.6g'%(0 if abs(x)<1e-9 else x) for x in v)
def inertial(m,c,I): return '    <inertial>\n      <origin xyz="%s" rpy="0 0 0"/>\n      <mass value="%.5f"/>\n      <inertia ixx="%.4e" ixy="%.4e" ixz="%.4e" iyy="%.4e" iyz="%.4e" izz="%.4e"/>\n    </inertial>\n'%(f(c),m,*I)
def boxI(m,s): x,y,z=s; return (m*(y*y+z*z)/12,0,0,m*(x*x+z*z)/12,0,m*(x*x+y*y)/12)
def vis(g,mat,o='0 0 0',r='0 0 0'): return '    <visual>\n      <origin xyz="%s" rpy="%s"/>\n      <geometry>%s</geometry>\n      <material name="%s"/>\n    </visual>\n'%(o,r,g,mat)
mesh=lambda n:'<mesh filename="@@%s.stl"/>'%n
def col(g,o): return '    <collision>\n      <origin xyz="%s" rpy="0 0 0"/>\n      <geometry>%s</geometry>\n    </collision>\n'%(o,g)
def link(n,body): return '  <link name="%s">\n%s  </link>\n'%(n,body)
def fixed(n,p,c,xyz,rpy='0 0 0'): return '  <joint name="%s" type="fixed">\n    <parent link="%s"/>\n    <child link="%s"/>\n    <origin xyz="%s" rpy="%s"/>\n  </joint>\n'%(n,p,c,f(xyz),rpy)
def lump(n,m,s,extra=''): return link(n,inertial(m,(0,0,0),boxI(m,s))+extra)
def common(): return lump('electronics_extra',.105,(.1,.06,.03))+fixed('electronics_extra_joint','base_link','electronics_extra',(0,0,-.01))+link('back_mount',inertial(.037,(.0115,0,.0285),boxI(.037,(.127,.048,.01)))+vis(mesh('mount_back_plate'),'dark')+vis(mesh('mount_clamp_plate'),'dark'))+fixed('back_mount_joint','base_link','back_mount',(0,0,0))
def lidar(x,back):
    o=lump('raspberry_pi',.085,(.085,.056,.02))+fixed('raspberry_pi_joint','base_link','raspberry_pi',(0,0,-.01))
    o+=link('lidar_plate',inertial(.016,(.01,0,.0363),boxI(.016,(.08,.06,.005)))+vis(mesh('mount_lidar_plate'),'grey'))+fixed('lidar_plate_joint','back_mount','lidar_plate',(x,0,0),'0 0 0' if back else '0 0 3.141593')
    o+=lump('lidar',.110,(.0556,.0556,.0413),vis('<box size="0.0556 0.0556 0.0231"/>','dark','0 0 -0.0091')+vis('<cylinder radius="0.024" length="0.0182"/>','black','0 0 0.01155')+col('<box size="0.0556 0.0556 0.0413"/>','0 0 0'))+fixed('lidar_joint','back_mount','lidar',(x,0,Z2+.02065))
    return o+'  <link name="laser"/>\n'+fixed('laser_joint','lidar','laser',(0,0,.0298-.02065))
def arm(x):
    X=ET.parse(KEEP).getroot(); t=lambda s:[float(a) for a in s.split()]
    o=link('arm_plate',inertial(.045,(0,0,.0363),boxI(.045,(.12,.12,.005)))+vis(mesh('mount_arm_plate'),'grey'))+fixed('arm_plate_joint','back_mount','arm_plate',(x,0,0))
    for l in X.findall('link'):
        n=l.get('name'); i=l.find('inertial'); m=float(i.find('mass').get('value'))*PRINT; c=t(i.find('origin').get('xyz')); q=i.find('inertia'); I=[float(q.get(a))*PRINT for a in('ixx','ixy','ixz','iyy','iyz','izz')]
        if n in MOT:                                    # add the motor as a point weight plus its own box
            mm,p=MOT[n],POS[n]; M=m+mm; C=[(m*a+mm*b)/M for a,b in zip(c,p)]; J=[a+b for a,b in zip(I,boxI(mm,(.04,.04,.02)))]
            for w,r in((m,[a-b for a,b in zip(c,C)]),(mm,[a-b for a,b in zip(p,C)])): a,b,d=r; J=[k+w*v for k,v in zip(J,(b*b+d*d,-a*b,-a*d,a*a+d*d,-b*d,a*a+b*b))]
            m,c,I=M,C,J
        o+=link('arm_'+n,inertial(m,c,I)+vis(mesh('arm_'+n),'yellow' if n in('link_2','link_4','link_6') else 'dark')+(col('<cylinder radius="0.05" length="0.06"/>','0 0 0.03') if n=='base_link' else ''))
    o+=fixed('arm_mount_joint','arm_plate','arm_base_link',(0,0,Z2),'0 0 1.570796')
    for j in X.findall('joint'):
        n=j.get('name'); g=j.find('origin'); big=n in['joint_%d'%k for k in range(1,6)]; ty=j.get('type')
        o+='  <joint name="arm_%s" type="%s">\n    <parent link="arm_%s"/>\n    <child link="arm_%s"/>\n    <origin xyz="%s" rpy="%s"/>\n'%(n,ty,j.find('parent').get('link'),j.find('child').get('link'),f(t(g.get('xyz'))),f(t(g.get('rpy'))))
        if ty!='fixed': l=j.find('limit'); o+='    <axis xyz="%s"/>\n    <limit lower="%s" upper="%s" effort="%s" velocity="6.16"/>\n    <dynamics damping="0.02" friction="0.03"/>\n'%(f(t(j.find('axis').get('xyz'))),l.get('lower'),l.get('upper'),'1.08' if big else '0.18')
        o+='  </joint>\n'
    return o
base=open(D+'urdf/spotmicro_mg996r.urdf').read(); a='  <link name="base_link">'; assert base.count(a)==1
base=base.replace(a,'  <material name="grey"><color rgba="0.55 0.57 0.6 1"/></material>\n  <material name="black"><color rgba="0.03 0.03 0.035 1"/></material>\n'+a)
for name,add,what in(('lidar',lambda:common()+lidar(LXC,0),'back mount and RPLIDAR C1'),('arm',lambda:common()+arm(AX),'back mount and ALVE-X arm'),('arm_lidar',lambda:common()+arm(AXL)+lidar(LXR,1),'back mount, ALVE-X arm and RPLIDAR C1')):
    o=base.replace('</robot>',add()+'</robot>').replace('<!-- SpotMicro v2 refitted','<!-- With %s. SpotMicro v2 refitted'%what)
    open(D+'urdf/spotmicro_mg996r_%s.urdf'%name,'w').write(o.replace('@@','../meshes/'))
    open(D+'urdf/spotmicro_mg996r_%s_ros.urdf'%name,'w').write(o.replace('@@','package://spotmicro_mg996r_description/meshes/').replace('../meshes/','package://spotmicro_mg996r_description/meshes/'))
    print('wrote',name)
