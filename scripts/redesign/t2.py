from walk import *
for lim in (6.5,7,7.5): run(.176,lim,'trot',lat=.04,per=.6)
run(.176,9.4,'trot',lat=.04,per=.6); run(.176,9.4,'rise',6)
m,d=run(.176,11,'stand',3); print('contacts',{(m.body(m.geom_bodyid[c.geom1]).name,m.body(m.geom_bodyid[c.geom2]).name) for c in d.contact})
# peak joint speed commanded in the trot
ts=np.arange(0,.6,.002);q=[]
for t in ts:
    p=t/.6%1;du=NEW['duty']
    if p<du:x=NEW['stride']*(.5-p/du);z=0
    else:q0=(p-du)/(1-du);x=NEW['stride']*(-.5+q0-np.sin(2*np.pi*q0)/(2*np.pi));z=NEW['lift']*.5*(1-np.cos(2*np.pi*q0))
    q.append(leg_q(x+NEW['xoff'],.176-z,1,.04))
print('peak joint speed rad/s',np.abs(np.gradient(np.array(q),ts,axis=0)).max(0).round(2),'joint angles at H=176',np.degrees(leg_q(NEW['xoff'],.176,1,.04)).round(0))
