import sim
G=[(.156,.5,.036,.012),(.164,.7,.024,.012),(.164,.5,.024,.012),(.156,.4,.024,.012)]
import sys
for ex in [float(sys.argv[1])]:
  s=sim.run(ex,1.08,'stand',H=.156,dur=6)
  print('MASS',s['mass'],'stand knee',s['knee'],'A',s['meanA'])
  for kg in [11,9.4,8,7,5.5]:
    o=[]
    for H,T,st,l in G:
      r=sim.run(ex,kg*.0980665,'trot',H=H,T=T,step=st,lift=l,dur=14)
      o.append('FELL@%.1f'%r[2] if isinstance(r,tuple) else 'FELL' if r['fell'] else 'v%d kn%.1f(%.0f%%) A%.1f p99 %.1f'%(r['v'],r['knee'],r['knee']/kg*100,r['meanA'],r['p99A']))
    print('  lim',kg,' | '.join(o))
