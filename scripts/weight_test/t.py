import sim
print(sim.ik(0,.16),sim.ik(.024,.16),sim.ik(0,.164))
import mujoco,itertools
best=[]
for H,T,step,lift in itertools.product([.156,.164],[.4,.5,.7],[.024,.036],[.012,.02]):
    r=sim.run(0,1.08,'trot',H=H,T=T,step=step,lift=lift,dur=8)
    print(H,T,step,lift, r if isinstance(r,tuple) else {k:(v if isinstance(v,(bool,type(None))) else float(v)) for k,v in r.items()})
