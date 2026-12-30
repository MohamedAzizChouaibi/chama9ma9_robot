import os as _os; _HERE=_os.path.dirname(_os.path.abspath(__file__)); _ROOT=_os.path.dirname(_os.path.dirname(_HERE))  # paths made local
import trimesh,numpy as np,sys
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
S=_ROOT+'/original_design/'
names=sys.argv[2:]
fig=plt.figure(figsize=(15,4.6*len(names)))
k=1
for n in names:
    m=trimesh.load(n if '/' in n else S+n+'.stl')
    m.fix_normals()
    for (e,a) in [(35,-60),(35,120),(-35,-60)]:
        ax=fig.add_subplot(len(names),3,k,projection='3d',proj_type='ortho');k+=1
        l=np.array([.3,-.5,.8]) if e>0 else np.array([.3,-.5,-.8]); l=l/np.linalg.norm(l)
        c=.35+.6*np.clip(np.abs(m.face_normals@l),0,1)
        cols=np.stack([c*.6,c*.8,c,np.ones_like(c)],1)
        ax.add_collection3d(Poly3DCollection(m.triangles,facecolors=cols,linewidths=0))
        b=m.bounds;ax.set_xlim(b[:,0]);ax.set_ylim(b[:,1]);ax.set_zlim(b[:,2]);ax.set_box_aspect(tuple(m.extents));ax.view_init(e,a);ax.set_title(n.split('/')[-1],fontsize=8);ax.tick_params(labelsize=6)
plt.tight_layout();plt.savefig(sys.argv[1],dpi=70)
