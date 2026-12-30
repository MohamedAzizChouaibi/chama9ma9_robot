"""Earlier test program (26 Dec 2026), now only used for the legs-in-the-air clip.
Walking/standing test with servo flaws. Reads the project files, changes nothing in them."""
import sys
import os
sys.path[:0] = [os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', d) for d in ('scripts/redesign', 'redesign')]
sys.dont_write_bytecode = True
import numpy as np, mujoco
from multiprocessing import Pool
from sim import src, KG, LEG, JN
from walk import leg_q, W0

SG = dict(front_left=1, front_right=-1, rear_left=1, rear_right=-1)
NAMES = [l + '_' + j for l in LEG for j in JN]
# play: total gear play (deg), db: total deadband (deg), delay: extra command delay (s), step: command step (deg)
BASE = dict(play=0., db=0., delay=0., step=0., volt=1., stall=11., per=.6, H=.176, stride=.04, lift=.018,
            mode='trot', model='zone', kp=25., kd=.35, fr=.9, extra=0., dt=.001, seed=None, T=10., lat=.04,
            trim=0., push=0., fbdelay=0., rec=0)
PERFECT = dict()
GOOD = dict(play=1., db=.45, delay=.02, step=.44)
TYPICAL = dict(play=2., db=.9, delay=.04, step=.44)
WORN = dict(play=4., db=1.8, delay=.06, step=.44)


def build(c):
    sp = mujoco.MjSpec.from_string(src)
    if c['mode'] != 'air':
        sp.body('base_link').add_freejoint()
        g = sp.worldbody.add_geom()
        g.type = mujoco.mjtGeom.mjGEOM_PLANE
        g.size = [5, 5, .1]
        g.friction = [c['fr'], .005, .0001]
        g.priority = 1                       # else MuJoCo takes the larger of floor and foot grip (1.0)
    for n in NAMES:
        a = sp.add_actuator()
        a.name = n
        a.target = n
        a.trntype = mujoco.mjtTrn.mjTRN_JOINT
        a.set_to_position(kp=c['kp'], kv=c['kd'])
        a.forcelimited = 1
        a.forcerange = [-1, 1]
        sp.joint(n).armature = .004
    if c['model'] != 'zone' and c['play'] > 0:       # real hinge with limited free travel
        for b in sp.bodies:
            for jt in list(b.joints):
                if jt.name in NAMES:
                    p = b.add_joint()
                    p.name = jt.name + '_play'
                    p.type = mujoco.mjtJoint.mjJNT_HINGE
                    p.axis = jt.axis
                    p.pos = jt.pos
                    h = c['play'] / 2
                    p.range = [-h, h] if sp.compiler.degree else [-np.radians(h), np.radians(h)]
                    p.limited = 1
                    p.armature = .0002
                    p.solref_limit = [.002, 1]
    sp.option.timestep = c['dt']
    return sp.compile()


def run(cfg):
    c = {**BASE, **cfg}
    rng = np.random.default_rng(c['seed'])
    noisy = c['seed'] is not None
    off = np.zeros(12)
    sk = np.ones(12)
    phase0 = 0.
    delay = c['delay']
    if noisy:                                        # every robot copy is a bit different
        off = np.radians(rng.normal(0, 1.0, 12))     # horn calibration error
        sk = rng.uniform(.9, 1.0, 12)                # servo strength spread
        phase0 = rng.uniform(0, 1)
        delay *= rng.uniform(.75, 1.25)
        c['fr'] *= rng.uniform(.8, 1.1)
    m = build(c)
    d = mujoco.MjData(m)
    if c['extra']:
        b = m.body('base_link').id
        k = (m.body_mass[b] + c['extra']) / m.body_mass[b]
        m.body_mass[b] *= k
        m.body_inertia[b] *= k
        mujoco.mj_setConst(m, d)
        mujoco.mj_resetData(m, d)
    qa = [m.jnt_qposadr[m.joint(n).id] for n in NAMES]
    va = [m.jnt_dofadr[m.joint(n).id] for n in NAMES]
    pj = c['model'] != 'zone' and c['play'] > 0
    pa = [m.jnt_qposadr[m.joint(n + '_play').id] for n in NAMES] if pj else None
    act = [m.actuator(n).id for n in NAMES]
    mode, H, per = c['mode'], c['H'], c['per']
    if mode == 'crawl':
        ph, du = dict(rear_left=0, front_left=.25, rear_right=.5, front_right=.75), .80
    else:
        ph, du = dict(front_left=0, rear_right=0, front_right=.5, rear_left=.5), .62
    st = np.radians(c['step'])
    trim = np.radians(c['trim'])

    def tgt(t):
        s = np.clip(t - 1.5, 0, 1) if mode in ('trot', 'crawl') else 0
        u = []
        for l in LEG:
            x = z = 0.
            if mode in ('trot', 'crawl'):
                p = (t / per + ph[l] + phase0) % 1
                if p < du:
                    x = c['stride'] * (.5 - p / du)
                else:
                    q = (p - du) / (1 - du)
                    x = c['stride'] * (-.5 + q)
                    z = c['lift'] * .5 * (1 - np.cos(2 * np.pi * q))
            ly = c['lat']
            if mode == 'crawl':
                ly += SG[l] * .024 * np.sin(2 * np.pi * (t / per + phase0 + .17)) * s
            u += leg_q(x * s, H - z * s, SG[l], ly)
        u = np.array(u)
        u[2::3] += trim                              # optional knee correction for sag
        return np.round(u / st) * st if st else u

    dz = np.radians(c['play'] / 2 + c['db'] / 2) if c['model'] == 'zone' else np.radians(c['db'] / 2)
    lim = c['stall'] * c['volt'] * sk * KG
    w0 = W0 * c['volt']
    if mode != 'air':
        d.qpos[2] = H + .0108 + .003
        d.qpos[3] = 1
    d.qpos[qa] = tgt(0) + off
    m.actuator_forcerange[act, 0] = -lim
    m.actuator_forcerange[act, 1] = lim
    dt = c['dt']
    every = int(round(.02 / dt))
    buf = []
    hist = []
    lag = int(round(c['fbdelay'] / c['dt']))
    base = m.body('base_link').id if mode != 'air' else None
    gyro, tilts, tau, qs, vs, hs, errs = [], [], [], [], [], [], []
    start = None
    yaw = []
    fall = False
    frames = []
    for n in range(int(c['T'] / dt)):
        if c['rec'] and n % int(round(1 / c['rec'] / dt)) == 0:
            pose = d.qpos[:7].copy() if mode != 'air' else np.array([0, 0, .32, 1, 0, 0, 0.])
            frames.append(np.r_[pose, d.qpos[qa] + (d.qpos[pa] if pj else 0)])
        t = n * dt
        if n % every == 0:
            buf.append((t, tgt(t) + off))
        while len(buf) > 1 and buf[1][0] <= t - delay:
            buf.pop(0)
        cmd = buf[0][1]
        q = d.qpos[qa]
        qfb = q + d.qpos[pa] if (pj and c['model'] == 'inside') else q   # pot on output shaft
        hist.append(qfb.copy())
        if len(hist) > lag + 1:
            hist.pop(0)
        e = cmd - hist[0]                            # servo's own sensing lag
        if c['push']:
            d.xfrc_applied[base, 1] = c['push'] if 4 <= t < 4.1 else 0
        d.ctrl[act] = q + np.sign(e) * np.maximum(np.abs(e) - dz, 0)
        v = d.qvel[va]
        f = d.actuator_force[act]
        av = lim * np.where(np.sign(f) * v > 0, np.clip(1 - np.abs(v) / w0, .02, 1), 1)
        m.actuator_forcerange[act, 0] = -av
        m.actuator_forcerange[act, 1] = av
        mujoco.mj_step(m, d)
        if mode != 'air':
            w, x, y, z = d.qpos[3:7]
            tilt = np.degrees(np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1)))
            if tilt > 45 or d.qpos[2] < .6 * H:
                fall = True
                break
        if t >= 3 and n % max(1, int(round(.002 / dt))) == 0:
            total = d.qpos[qa] + (d.qpos[pa] if pj else 0)
            qs.append(total)
            vs.append(d.qvel[va] + (d.qvel[[m.jnt_dofadr[m.joint(nm + '_play').id] for nm in NAMES]] if pj else 0))
            tau.append(d.actuator_force[act] / KG)
            errs.append(np.degrees(cmd - total))
            if mode != 'air':
                if start is None:
                    start = d.qpos[:2].copy()
                gyro.append(d.qvel[3:5].copy())
                tilts.append(tilt)
                hs.append(d.qpos[2])
                yaw.append(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    if fall:
        return dict(fall=True)
    tau = np.abs(tau)
    out = dict(fall=False,
               knee=float(np.sqrt((tau.reshape(-1, 4, 3) ** 2).mean(0))[:, 2].max()),
               sat=float((tau > .9 * c['stall'] * c['volt']).any(1).mean() * 100),
               err=float(np.sqrt((np.array(errs) ** 2).mean())),
               jvel=float(np.degrees(np.sqrt((np.array(vs) ** 2).mean(0)).max())),
               jpp=float(np.degrees(np.ptp(np.array(qs), axis=0).max())))
    late = np.array(vs)[-int(len(vs) * 2 / (c['T'] - 3)):]
    out['late'] = float(np.degrees(np.sqrt((late ** 2).mean(0))).max())
    if mode != 'air':
        dur = c['T'] - 3
        out['ok'] = bool(max(tilts) < 20 and hs[-1] > .8 * H)      # same pass rule as walk.py
        move = d.qpos[:2] - start
        out.update(speed=float(move[0] * 1000 / dur),
                   path=float(np.linalg.norm(move) * 1000 / dur),
                   yaw=float(np.degrees(np.unwrap(yaw)[-1])),
                   shake=float(np.sqrt((np.degrees(np.array(gyro)) ** 2).sum(1).mean())),
                   tilt=float(np.mean(tilts)), tiltmax=float(np.max(tilts)), h=float(np.mean(hs) * 1000))
    if c['rec']:
        out['frames'] = np.array(frames, dtype=np.float32)
    return out


def table(title, rows, keys=('speed', 'path', 'yaw', 'shake', 'tiltmax', 'sat'), seeds=12, pool=None, seed0=0):
    """rows: list of (label, cfg). seeds=0 gives one run with no randomness."""
    jobs = []
    for _, cfg in rows:
        jobs += [dict(cfg, seed=s) for s in range(seed0, seed0 + seeds)] if seeds else [cfg]
    res = pool.map(run, jobs, chunksize=1)
    n = seeds or 1
    print('\n== ' + title + ('  (mean +- spread of %d random robots)' % n if seeds else ''))
    print('%-28s %-7s ' % ('case', 'failed') + ' '.join('%12s' % k for k in keys))
    for i, (label, _) in enumerate(rows):
        a = res[i * n:(i + 1) * n]
        ok = [r for r in a if not r['fall']]
        passed = [r for r in ok if r.get('ok', True)]
        line = '%-28s %-7s ' % (label, '%d/%d' % (n - len(passed), n))
        for k in keys:
            if not ok:
                line += '%12s ' % '-'
            elif seeds:
                v = [r[k] for r in ok]
                line += '%12s ' % ('%.1f+-%.1f' % (np.mean(v), np.std(v)))
            else:
                line += '%12.1f ' % ok[0][k]
        print(line, flush=True)
