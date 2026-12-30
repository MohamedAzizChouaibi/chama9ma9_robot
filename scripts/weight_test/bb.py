import trimesh,sys,glob
for f in sorted(glob.glob(sys.argv[1]+'/*.stl')):
    m=trimesh.load(f); print(f.split('/')[-1],m.extents.round(1),round(m.volume/1000,1))
