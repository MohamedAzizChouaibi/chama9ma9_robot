"""Run the physics (needs mujoco) and save the robot's motion to motion.npz next to render.py"""
import os, sys, numpy as np
os.environ.setdefault('OMP_NUM_THREADS', '1')
HERE = os.path.dirname(os.path.abspath(__file__))
sys.dont_write_bytecode = True
sys.path[:0] = [os.path.join(HERE, '..', 'scripts', 'sim_test'), os.path.join(HERE, '..', 'sim_test')]
from multiprocessing import Pool
import robot_test as T

FPS = 20                                        # 20 frames/s; physics runs at 1000 steps/s
WEAK = dict(T.TYP, stall=8.)
SHOTS = {                                       # name: settings. Gear play model A, the slower and more careful one
    'old_alone': dict(T.CASES['alone'], **T.TYP, **T.OLD),
    'new_alone': dict(T.CASES['alone'], **T.TYP, **T.NEW),
    'new_lidar': dict(T.CASES['lidar'], **T.TYP, **T.NEW),
    'new_arm': dict(T.CASES['arm'], **T.TYP, **T.NEW),
    'new_both': dict(T.CASES['both'], **T.TYP, **T.NEW),
    'arm_weak_old': dict(T.CASES['arm'], **WEAK, **T.OLD),
    'arm_weak_new': dict(T.CASES['arm'], **WEAK, **T.NEW),
}


def air(name):
    import harness as h
    AIR = dict(mode='air', T=11., dt=.0005, model='inside', rec=FPS)
    return h.run(dict(h.TYPICAL, **AIR) if name == 'air_ok' else dict(h.TYPICAL, **dict(AIR, play=4., fbdelay=.03)))


if __name__ == '__main__':
    data, info = {}, []
    with Pool(max(1, os.cpu_count() - 4)) as P:
        jobs = [dict(c, seed=s, T=11., rec=FPS) for c in SHOTS.values() for s in range(100, 112)]
        res = P.map(T.run, jobs, chunksize=1)
        for i, name in enumerate(SHOTS):
            r = res[12 * i:12 * i + 12]
            ok = sum(x['ok'] for x in r)
            v = np.array([x.get('speed', -1e3) for x in r])
            k = int(np.argsort(v)[6])                                   # a typical robot, not the best or worst
            data[name] = r[k]['frames'].astype(np.float32)
            info.append('%-13s %2d of 12 robots walked; shown: seed %d, %s' % (name, ok, 100 + k, 'fell or sank after %.1f s' % r[k]['tfall'] if r[k]['fall'] else '%.0f mm/s%s' % (v[k], '' if r[k]['ok'] else ', counted as failed')))
        for name, r in zip(('air_ok', 'air_buzz'), P.map(air, ('air_ok', 'air_buzz'))):
            data[name] = r['frames']
            info.append('%-13s legs in the air, worst joint swing %.1f deg' % (name, r['jpp']))
    out = HERE if os.path.exists(os.path.join(HERE, 'render.py')) else os.path.join(HERE, '..')
    np.savez_compressed(os.path.join(out, 'motion.npz'), fps=FPS, **data)
    open(os.path.join(out, 'motion_info.txt'), 'w').write('\n'.join(info) + '\n')
    print('\n'.join(info))
