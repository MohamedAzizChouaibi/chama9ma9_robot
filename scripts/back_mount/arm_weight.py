"""Weight, reach and balance of the ALVE-X arm on the robot. Reads the arm files only. Usage: python3 arm_weight.py '<arm folder>'"""
import numpy as np,sys,glob,os,xml.etree.ElementTree as ET
D=sys.argv[1] if len(sys.argv)>1 else '/home/shuayb/dia/ALVE-X ROBOT ARM'; U=D+'/ALVE-XXX ROBOT ARM urdf FINAL/'
def stl(f):
    b=open(f,'rb').read();n=int.from_bytes(b[80:84],'little'); return np.frombuffer(b,np.dtype([('n','<3f4'),('v','<9f4'),('a','<u2')]),n,84)['v'].reshape(-1,3,3).astype(float)
def va(t): return abs(np.einsum('ij,ij->i',t[:,0],np.cross(t[:,1],t[:,2])).sum())/6,np.linalg.norm(np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]),axis=1).sum()/2
def g(v,a): s=min(v,a*1.08); return 1.24e-3*(s+.25*(v-s))      # 3 walls, 25% infill, same recipe as the robot
Q={'Robotic_Arm_Finger.stl':2,'Robotic_Arm_Finger_Pad.stl':2,'Robotic_Arm_Forward_Hinge_Arm.stl':2}
tot={}
for c in('Black parts','Orange parts'):
    for f in sorted(glob.glob(D+'/'+c+'/*')):
        q=Q.get(os.path.basename(f),1); m=q*g(*va(stl(f))); tot[c]=tot.get(c,0)+m; print('  %-42s x%d %6.1f g'%(os.path.basename(f),q,m))
print('PRINT',{k:round(v) for k,v in tot.items()},'total %.0f g = %.0f m, with 15%% waste %.0f g'%(sum(tot.values()),sum(tot.values())/1.24e-3/(np.pi*.875**2)/1e3,1.15*sum(tot.values())))
def rpy(r): a,b,c=r; ca,sa,cb,sb,cc,sc=np.cos(a),np.sin(a),np.cos(b),np.sin(b),np.cos(c),np.sin(c); return np.array([[cb*cc,sa*sb*cc-ca*sc,ca*sb*cc+sa*sc],[cb*sc,sa*sb*sc+ca*cc,ca*sb*sc-sa*cc],[-sb,sa*cb,ca*cb]])
def H(R,t): m=np.eye(4); m[:3,:3]=R; m[:3,3]=t; return m
def ax(a,t): a=np.array(a,float); a/=np.linalg.norm(a); K=np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]]); return np.eye(3)+np.sin(t)*K+(1-np.cos(t))*K@K
X=ET.parse(glob.glob(U+'urdf/*.urdf')[0]).getroot(); f3=lambda s:[float(x) for x in s.split()]
def fk(q):
    T={'base_link':np.eye(4)}
    for j in X.findall('joint'):
        o=j.find('origin'); a=j.find('axis'); T[j.find('child').get('link')]=T[j.find('parent').get('link')]@H(rpy(f3(o.get('rpy'))),f3(o.get('xyz')))@H(ax(f3(a.get('xyz')),q.get(j.get('name'),0.)) if a is not None and any(f3(a.get('xyz'))) else np.eye(3),[0,0,0])
    return T
if __name__=='__main__':
    print('JOINTS',[(j.get('name'),j.get('type'),j.find('parent').get('link'),j.find('child').get('link')) for j in X.findall('joint')])
    M={}; C={}; tr=sum(tot.values())
    for l in X.findall('link'): i=l.find('inertial'); M[l.get('name')]=float(i.find('mass').get('value')); C[l.get('name')]=np.array(f3(i.find('origin').get('xyz')))
    k=tr/1000/sum(M.values()); print('solid mass in the arm file %.2f kg, printed %.2f kg'%(sum(M.values()),tr/1000))
    SV=[('base_link',(0,0,.03),.055),('link_1',(0,.0594,.0174),.055),('link_3',(0,0,0),.055),('link_4',(0,0,.02),.055),('link_5',(0,0,0),.055),('link_5',(0,0,-.03),.014),('link_6',(0,0,.2),.014)]
    ms=sum(s[2] for s in SV); print('motors assumed %.0f g, arm total about %.2f kg'%(ms*1000,tr/1000+ms))
    for nm,q in(('zero',{}),('reach forward',{'joint_2':np.radians(-60),'joint_3':np.radians(0)}),('reach forward b',{'joint_2':np.radians(60)}),('elbow+60',{'joint_3':np.radians(60)}),('elbow-60',{'joint_3':np.radians(-60)}),('fold a',{'joint_2':np.radians(50),'joint_3':np.radians(80)}),('fold b',{'joint_2':np.radians(-50),'joint_3':np.radians(-80)}),('fold c',{'joint_2':np.radians(-50),'joint_3':np.radians(80)}),('fold d',{'joint_2':np.radians(50),'joint_3':np.radians(-80)})):
        T=fk(q); c=sum(m*k*(T[n]@np.r_[C[n],1])[:3] for n,m in M.items())+sum(m*(T[n]@np.r_[np.array(p),1])[:3] for n,p,m in SV); mt=tr/1000+ms; c/=mt
        P=np.vstack([(stl(U+'meshes/%s.STL'%n).reshape(-1,3)[::7]@T[n][:3,:3].T+T[n][:3,3]) for n in T if os.path.exists(U+'meshes/%s.STL'%n)]); print('%-16s forward reach %4.0f mm, back %4.0f, height %4.0f, lowest %4.0f | arm centre of mass %4.0f mm ahead of its base'%(nm,-P[:,1].min()*1e3,P[:,1].max()*1e3,P[:,2].max()*1e3,P[:,2].min()*1e3,-c[1]*1e3))
    # ---- effect on the robot: same knee formula as the project's walking pose (two legs down), robot 2218 g with everything on board
    A=np.array([.01382,-.10742])*.8;l1=np.hypot(*A);a0=np.arctan2(A[0],-A[1]);l2=.0932
    def knee(W,Hh=.176,lat=.04):
        D=Hh-.0192+.01075;L=np.sqrt(D*D+lat*lat-.0565**2);o=[]
        for x in np.linspace(-.02,.02,9): h=L-.01075;d=np.hypot(x,h);be=np.arccos((l1**2+d*d-l2**2)/(2*l1*d));q=-(np.arctan2(x,h)-be-a0);o.append(W*.5*100*abs(x-(A[0]*np.cos(q)+A[1]*np.sin(q))))
        return max(o)
    ma=tr/1000+ms+.045+.037
    for lab,W in(('robot with everything, no arm',2.218),('stage 1 robot + arm',1.983+ma),('robot with everything + arm',2.218+ma)): print('KNEE %-30s %.2f kg | two legs down %.1f kg.cm = %.0f%% of 11, %.0f%% of 8 | all four legs %.0f%% of 11'%(lab,W,knee(W),knee(W)/11*100,knee(W)/8*100,knee(W)/22*100))
    for lab,q,x0 in(('working pose',dict(joint_2=15,joint_3=20,joint_5=25),6),('folded',dict(joint_2=45,joint_3=62,joint_5=20),6),('reaching far',dict(joint_2=-60),6),('working, with LiDAR behind',dict(joint_2=15,joint_3=20,joint_5=25),34)):
        T=fk({a:np.radians(b) for a,b in q.items()}); c=(sum(m*k*(T[n]@np.r_[C[n],1])[:3] for n,m in M.items())+sum(m*(T[n]@np.r_[np.array(p),1])[:3] for n,p,m in SV))/(tr/1000+ms); print('BALANCE %-28s whole robot centre moves %.0f mm forward'%(lab,(x0-c[1]*1e3)*(tr/1000+ms)/(2.0+tr/1000+ms)))
