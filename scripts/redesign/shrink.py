"""80 % robot: shorten only the plain stretches between joints. Motor pockets, ears, discs and screw
holes lie outside every squeezed zone, so they keep their size. Millimetres, each part's own frame."""
import numpy as np, trimesh, manifold3d as mf
K=0.8
THIGH_CUT=(1-K)*107.42; THIGH_SIDE=(1-K)*13.82     # hip -> knee, down and forward
SHIN_CUT=(1-K)*116.5                                # knee -> foot
BODY_CUT=(1-K)*(90.25+94.25)                        # front hips -> rear hips
def removed(v,zones,total):
    """length taken out below coordinate v when `total` is spread over the zones"""
    w=sum(b-a for a,b in zones); assert total<w,(total,w)
    return sum(np.clip(v,a,b)-a for a,b in zones)*total/w
def warp(m,fn):
    s=mf.Manifold(mf.Mesh(np.asarray(m.vertices,np.float32),np.asarray(m.faces,np.uint32)))
    assert s.status()==mf.Error.NoError,s.status()
    def f(p):
        q=np.array(p,dtype=np.float64); fn(q); return q
    g=s.refine_to_length(1.5).warp_batch(f).simplify(.005).to_mesh()
    return trimesh.Trimesh(np.array(g.vert_properties)[:,:3],np.array(g.tri_verts))
def thigh(q):                     # MidLimb: x runs knee(-) -> hip(+); hip end stays
    z=[(-20,15)]; r=removed(q[:,0],z,THIGH_CUT)
    q[:,1]+=THIGH_SIDE*(1-r/THIGH_CUT); q[:,0]+=THIGH_CUT-r
def cover(q):                     # MidLimbCover: z = 74.83 - (thigh x); x is the thigh's sideways y
    z=[(74.83-15,74.83+20)]; r=removed(q[:,2],z,THIGH_CUT)
    q[:,0]+=THIGH_SIDE*(r/THIGH_CUT); q[:,2]-=r
def shin(q):                      # Wrist: x runs knee(-) -> foot(+); knee end stays
    q[:,0]-=removed(q[:,0],[(-15,38)],SHIN_CUT)
def body(axis,zones):             # both ends move half the cut toward the middle
    def fn(q): q[:,axis]+=BODY_CUT/2-removed(q[:,axis],zones,BODY_CUT)
    return fn
CUTS={'L_MidLimb':thigh,'L_MidLimbCover':cover,'L_Wrist':shin,
      'Chassis_Side':body(0,[(-40,40)]),
      'Chassis_Baseplate':body(1,[(-44,-30),(-22,-4),(4,26)]),   # between the mounting holes
      'Cover_Top':body(2,[(25,155)]),'Cover_Bottom':body(2,[(25,155)])}
def apply(new):
    for n,fn in CUTS.items(): new[n]=warp(new[n],fn)
    for n in ('MidLimb','MidLimbCover','Wrist'):
        r=new['L_'+n].copy(); r.apply_transform(np.diag([1,-1,1,1]))
        if r.volume<0: r.invert()
        new['R_'+n]=r
