import os as _os; _HERE=_os.path.dirname(_os.path.abspath(__file__)); _ROOT=_os.path.dirname(_os.path.dirname(_HERE))  # paths made local
import trimesh,numpy as np,os
O=_HERE+'/output/parts/'
def M(R,t): m=np.eye(4);m[:3,:3]=np.array(R,float);m[:3,3]=t;assert abs(np.linalg.det(m[:3,:3])-1)<1e-6;return m
def ld(n): return trimesh.load(O+n+'.stl')
from shrink import K,THIGH_CUT,SHIN_CUT,BODY_CUT
H_=BODY_CUT/2
XF,XR,YR=90.25-H_,-94.25+H_,39.0
KN=np.array([13.82*K,29.0,-107.42*K]); FT=np.array([0,0,-116.5*K]); PO=np.array([0,27.5,-10.75])
hind=M([[0,-1,0],[0,0,-1],[1,0,0]],[-2.75,27.5,-10.75])
mid=M([[0,-1,0],[0,0,-1],[1,0,0]],[7.18,41.8,-51.2])
cov=mid@M([[0,0,-1],[1,0,0],[0,-1,0]],[74.83,1.45,7.35])
wri=M([[0,0,-1],[0,-1,0],[-1,0,0]],[15,8.45,-55.5])
a=np.arctan2(1.3,3.57)
zf=np.array([np.cos(a),0,np.sin(a)]);yf=np.array([0,1,0]);xf=np.cross(yf,zf)
foot=wri@M(np.c_[xf,yf,zf],[61-SHIN_CUT,8.45,15])
s_roll=hind@M([[1,0,0],[0,0,-1],[0,1,0]],[10.75,-16.5,27.5])
s_pit=mid@M(np.eye(3),[51.2,7.18,29.8])
s_kn=wri@M([[-1,0,0],[0,0,1],[0,1,0]],[-55.5,18.45,15])
# base plates: part z->+X, x->+Y, y->+Z  (origin: chassis centre X, roll-axis height)
P=[[0,0,1],[1,0,0],[0,1,0]]
F=[('F_I_Shoulder',M(P,[63.5-H_,0,-9.0])),('F_O_Shoulder',M(P,[116.0-H_,.36,-9.38+.13])),('B_I_Shoulder',M(P,[-68.5+H_,.06,-8.87])),('B_O_Shoulder',M(P,[-121.0+H_,0,-9.0]))]
F+=[('Cover_Top',M(P,[-90,0,13.6-9.0]))]
F+=[('Cover_Bottom',M([[0,0,1],[-1,0,0],[0,-1,0]],[-90,0,-13.6-9.0]))]
# chassis sides: part x->X ; y->Z ; z(thickness, open side) -> inward
sideL=M([[-1,0,0],[0,0,-1],[0,-1,0]] if 0 else [[1,0,0],[0,0,-1],[0,1,0]],[0,55.0,-2.75-9.0])
sideR=M([[-1,0,0],[0,0,1],[0,1,0]],[0,-55.0,-2.75-9.0])
F+=[('Chassis_Side',sideL),('Chassis_Side',sideR)]
_o=16.0
F=[f for f in F if not f[0].startswith('Cover')]
F+=[('Cover_Top',M(P,[-90+H_,0,_o-9])),('Cover_Bottom',M([[0,0,-1],[1,0,0],[0,-1,0]],[90-H_,0,-_o-9]))]
import trimesh.transformations as _T
F+=[('Head_RPiCam',M([[0,0,-1],[-1,0,0],[0,1,0]],[154.19-H_,0,-16.16-9])@_T.rotation_matrix(np.radians(-26),[1,0,0])),
    ('Butt_Empty',M(P,[-147.7+H_,0,.16-9])@_T.rotation_matrix(np.radians(-4.4),[1,0,0])),
    ('Chassis_Baseplate',M([[0,1,0],[-1,0,0],[0,0,1]],[0,0,-18.75]))]
