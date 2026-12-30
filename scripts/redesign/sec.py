import os as _os; _HERE=_os.path.dirname(_os.path.abspath(__file__)); _ROOT=_os.path.dirname(_os.path.dirname(_HERE))  # paths made local
import trimesh,numpy as np,sys
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
S=_ROOT+'/original_design/'
# usage: out  name:axis:val ...
A=sys.argv[2:];c=3;r=-(-len(A)//c);fig,axs=plt.subplots(r,c,figsize=(18,6*r));axs=np.ravel(axs)
for a,q in zip(axs,A):
    n,x,v=q.split(':');m=trimesh.load(n if '/' in n else S+n+'_v2.0.stl');k='xyz'.index(x);o=[i for i in range(3) if i!=k]
    N=np.eye(3)[k];s=m.section(plane_origin=N*float(v),plane_normal=N)
    if s is not None:
        for d in s.discrete: a.plot(d[:,o[0]],d[:,o[1]],lw=1)
    a.set_aspect('equal');a.set_title(q);a.grid(alpha=.4);a.set_xlabel('xyz'[o[0]]);a.xaxis.set_major_locator(plt.MultipleLocator(10));a.yaxis.set_major_locator(plt.MultipleLocator(5))
plt.tight_layout();plt.savefig(sys.argv[1],dpi=65)
