from walk import *
m=model(1);print([m.actuator(i).name for i in range(3)],m.jnt_dofadr[1:4])
from multiprocessing import Pool
J=[(H,lim,'trot',7.,.04,.03,per,lift) for H in(.168,.176) for lim in(7,8,9.4,11) for per,lift in((.6,.022),(.8,.022),(.5,.022))]+[(.176,l,'rise',6.) for l in(7,8,9.4,11)]
def f(a): run(*a)
if __name__=='__main__':
    with Pool(4) as p:p.map(f,J,chunksize=1)
