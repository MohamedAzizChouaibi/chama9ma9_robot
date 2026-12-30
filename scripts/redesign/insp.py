import os as _os; _HERE=_os.path.dirname(_os.path.abspath(__file__)); _ROOT=_os.path.dirname(_os.path.dirname(_HERE))  # paths made local
import trimesh,glob,os,sys
for f in sorted(glob.glob(_ROOT+'/original_design/*.stl')):
    m=trimesh.load(f); 
    print(os.path.basename(f),m.is_watertight,len(m.faces),m.bounds.round(1).tolist(),'ext',m.extents.round(1).tolist(),'cm3',round(m.volume/1000,1),'bodies',m.body_count,flush=True)
