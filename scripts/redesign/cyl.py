import os as _os; _HERE=_os.path.dirname(_os.path.abspath(__file__)); _ROOT=_os.path.dirname(_os.path.dirname(_HERE))  # paths made local
import trimesh,numpy as np,sys
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
S=_ROOT+'/original_design/'
def cyls(m,rmin=0.6,rmax=30):
    N=m.face_normals;out=[]
    for ax in range(3):
        ok=np.abs(N[:,ax])<1e-3
        A=m.face_adjacency;ang=m.face_adjacency_angles
        s=ok[A[:,0]]&ok[A[:,1]]&(ang<0.6)&(ang>1e-4)
        s2=ok[A[:,0]]&ok[A[:,1]]&(ang<=0.6)
        g=A[s2];n=len(N)
        _,lab=connected_components(coo_matrix((np.ones(len(g)),(g[:,0],g[:,1])),shape=(n,n)),directed=False)
        o=[i for i in range(3) if i!=ax]
        for L in np.unique(lab[g[:,0]]) if len(g) else []:
            f=np.where(lab==L)[0]
            v=m.vertices[np.unique(m.faces[f])]
            if len(np.unique(v[:,o].round(3),axis=0))<8: continue
            p=v[:,o];M=np.c_[2*p,np.ones(len(p))];x,*_=np.linalg.lstsq(M,(p**2).sum(1),rcond=None)
            r=np.sqrt(max(0,x[2]+x[0]**2+x[1]**2));err=np.abs(np.hypot(*(p-x[:2]).T)-r).max()
            if err>0.05 or not rmin<r<rmax: continue
            c=m.triangles_center[f][:,o]-x[:2];inner=(np.einsum('ij,ij->i',c,N[f][:,o])).mean()<0
            area=m.area_faces[f].sum();h=np.ptp(v[:,ax]);cov=area/(2*np.pi*r*h)*360
            out.append(('xyz'[ax],'HOLE' if inner else 'boss',round(2*r,2),x[:2].round(2).tolist(),[round(v[:,ax].min(),2),round(v[:,ax].max(),2)],int(cov)))
    return out
if __name__=='__main__':
    for n in sys.argv[1:]:
        print('==',n)
        for c in sorted(cyls(trimesh.load(n if '/' in n else S+n+'_v2.0.stl')),key=lambda c:(c[0],-c[2])): print('  axis %s %s d=%s ctr=%s span=%s cov=%d'%c)
