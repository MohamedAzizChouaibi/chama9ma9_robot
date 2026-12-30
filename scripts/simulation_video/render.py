#!/usr/bin/env python3
"""Draw motion.npz as an MP4 with the real robot meshes.
Needs only numpy, Pillow and ffmpeg (no GPU, no OpenGL, no physics).

  python3 render.py --preview         # a few still pictures in video/ to check the look
  python3 render.py                   # all clips, then joins them into video/robot.mp4
  python3 render.py --clip 2          # only clip 2 (use this if a long run gets cut off)
"""
import argparse, os, shutil, subprocess
import xml.etree.ElementTree as ET
from multiprocessing import Pool
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = HERE if os.path.isdir(os.path.join(HERE, 'simulation')) else os.path.dirname(os.path.dirname(HERE))
DESC = os.path.join(ROOT, 'simulation', 'spotmicro_mg996r_description')
OUT = os.path.join(HERE, 'video')
W, H, SS = 1280, 720, 2                      # video size and anti-alias factor
JOINTS = [l + '_' + j for l in ('front_left', 'front_right', 'rear_left', 'rear_right')
          for j in ('hip_roll', 'hip_pitch', 'knee')] + ['arm_joint_%d' % i for i in range(1, 7)]
COLORS = {'yellow': (242, 190, 36), 'dark': (62, 66, 74), 'servo': (40, 90, 170),
          'rubber': (45, 46, 50), 'grey': (140, 145, 153), 'black': (28, 30, 36)}

CLIPS = [
    ('1. Robot alone, typical motors: earlier walk and improved walk',
     [('old_alone', 'Earlier walk'), ('new_alone', 'Improved walk')]),
    ('2. Improved walk, typical motors: alone, with LiDAR, with arm',
     [('new_alone', 'Alone, 2.0 kg'), ('new_lidar', 'With LiDAR, 2.2 kg'), ('new_arm', 'With arm, 2.9 kg')]),
    ('3. With the arm: weak motors, and arm + LiDAR',
     [('arm_weak_old', 'Weak motors, earlier walk'), ('arm_weak_new', 'Weak motors, improved walk'),
      ('new_both', 'Arm + LiDAR, typical motors')]),
    ('4. Legs in the air: very loose gears AND a slow motor',
     [('air_ok', 'Typical motor'), ('air_buzz', 'Very loose gears + slow (worst case)')]),
]


# which robot model each recording uses, and the camera (distance, look height) of each clip
MODEL = dict(new_lidar='_lidar', new_arm='_arm', arm_weak_old='_arm', arm_weak_new='_arm', new_both='_arm_lidar')
CAMERA = [(.70, .10), (.98, .20), (.98, .20), (.70, .10)]


def font(size):
    for f in ('DejaVuSans.ttf', '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 'Arial.ttf'):
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default()


def load_stl(path):
    raw = open(path, 'rb').read()
    n = int(np.frombuffer(raw, '<u4', 1, 80)[0])
    if len(raw) == 84 + 50 * n:
        rec = np.frombuffer(raw, np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]), n, 84)
        return rec['v'].astype(float)
    v = [l.split()[1:] for l in raw.decode().splitlines() if l.strip().startswith('vertex')]
    return np.array(v, float).reshape(-1, 3, 3)


def rot(axis, a):
    x, y, z = axis / np.linalg.norm(axis)
    c, s, C = np.cos(a), np.sin(a), 1 - np.cos(a)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def rpy(r, p, y):
    return rot(np.array([0, 0, 1.]), y) @ rot(np.array([0, 1., 0]), p) @ rot(np.array([1., 0, 0]), r)


def origin(el):
    o = el.find('origin') if el is not None else None
    get = lambda k: np.array((o.get(k, '0 0 0') if o is not None else '0 0 0').split(), float)
    return get('xyz'), rpy(*get('rpy'))


def load_robot(variant):
    """links: name -> [(triangles, colour)], joints in parent-before-child order."""
    root = ET.parse(os.path.join(DESC, 'urdf', 'spotmicro_mg996r%s.urdf' % variant)).getroot()
    links = {}
    for link in root.findall('link'):
        parts = []
        for vis in link.findall('visual'):
            mesh = vis.find('geometry/mesh')
            p, R = origin(vis)
            if mesh is None:
                tri = primitive(vis.find('geometry'))
            else:
                tri = load_stl(os.path.join(DESC, 'urdf', mesh.get('filename')))
                tri = tri * np.array(mesh.get('scale', '1 1 1').split(), float)
            name = vis.find('material').get('name') if vis.find('material') is not None else 'dark'
            parts.append((tri @ R.T + p, COLORS.get(name, (150, 150, 150))))
        links[link.get('name')] = parts
    joints = []
    for j in root.findall('joint'):
        p, R = origin(j)
        ax = j.find('axis')
        joints.append(dict(name=j.get('name'), type=j.get('type'), parent=j.find('parent').get('link'),
                           child=j.find('child').get('link'), p=p, R=R,
                           axis=np.array(ax.get('xyz').split(), float) if ax is not None else None))
    children = {j['child'] for j in joints}
    base = next(n for n in links if n not in children)
    ordered, known = [], {base}
    while len(ordered) < len(joints):
        for j in joints:
            if j['parent'] in known and j['child'] not in known:
                ordered.append(j)
                known.add(j['child'])
    return links, ordered, base


def primitive(geo):
    """Triangles of a box or a cylinder (the LiDAR)."""
    box, cyl = geo.find('box'), geo.find('cylinder')
    if box is not None:
        x, y, h = np.array(box.get('size').split(), float) / 2
        ring = np.array([[x, y], [-x, y], [-x, -y], [x, -y]])
    else:
        a = np.linspace(0, 2 * np.pi, 28, endpoint=False)
        ring, h = float(cyl.get('radius')) * np.stack([np.cos(a), np.sin(a)], 1), float(cyl.get('length')) / 2
    lo, hi = np.c_[ring, np.full(len(ring), -h)], np.c_[ring, np.full(len(ring), h)]
    t = []
    for i in range(len(ring)):
        k = (i + 1) % len(ring)
        t += [[lo[i], lo[k], hi[k]], [lo[i], hi[k], hi[i]], [hi[i], hi[k], [0, 0, h]], [lo[k], lo[i], [0, 0, -h]]]
    return np.array(t, float)


def simplify(tri, target):
    """Vertex clustering: fewer triangles so drawing is fast. Grid grows until small enough."""
    cell = .0008
    while True:
        v = tri.reshape(-1, 3)
        key, inv = np.unique(np.round(v / cell).astype(np.int64), axis=0, return_inverse=True)
        inv = inv.reshape(-1)
        cnt = np.bincount(inv)
        nv = np.stack([np.bincount(inv, v[:, i]) / cnt for i in range(3)], 1)
        f = inv.reshape(-1, 3)
        f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
        if len(f) <= target:
            return nv[f]
        cell *= 1.25


def split_long(tri, longest=.015):
    """Cut big triangles so that far/near sorting stays correct."""
    for _ in range(6):
        e = np.linalg.norm(tri - np.roll(tri, -1, axis=1), axis=2)
        big = e.max(1) > longest
        if not big.any():
            break
        t, i = tri[big], e[big].argmax(1)
        k = np.arange(len(t))
        a, b, c = t[k, i], t[k, (i + 1) % 3], t[k, (i + 2) % 3]
        m = (a + b) / 2
        tri = np.concatenate([tri[~big], np.stack([a, m, c], 1), np.stack([m, b, c], 1)])
    return tri


ROBOT = {}


def robot(variant):
    if variant not in ROBOT:
        links, joints, base = load_robot(variant)
        total = sum(len(t) for parts in links.values() for t, _ in parts)
        for name, parts in links.items():
            links[name] = [(split_long(simplify(t, max(400, int((26000 if not variant else 34000) * len(t) / total)))), c) for t, c in parts]
        ROBOT[variant] = links, joints, base
    return ROBOT[variant]


def quat(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pose(frame, variant):
    """All robot triangles in world coordinates for one saved frame."""
    links, joints, base = robot(variant)
    angles = dict(zip(JOINTS, frame[7:]))
    T = {base: (quat(frame[3:7]), frame[:3])}
    for j in joints:
        R, p = T[j['parent']]
        Rj = R @ j['R']
        if j['type'] == 'revolute':
            Rj = Rj @ rot(j['axis'], angles.get(j['name'], 0.))
        T[j['child']] = (Rj, p + R @ j['p'])
    tris, cols = [], []
    for name, parts in links.items():
        R, p = T[name]
        for tri, col in parts:
            tris.append(tri @ R.T + p)
            cols.append(np.tile(col, (len(tri), 1)))
    return np.concatenate(tris), np.concatenate(cols).astype(float)


def panel(frame, width, height, look, label, start, variant='', dist=.70):
    w, h = width * SS, height * SS
    img = Image.new('RGB', (w, h), (221, 228, 236))
    az, el = np.radians(-58), np.radians(17)
    eye = look + dist * np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    fwd = (look - eye) / dist
    right = np.cross(fwd, [0, 0, 1.])
    right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    B = np.stack([right, up, fwd])
    f = 1.55 * min(w, h * .9)

    def project(pts):
        c = (pts - eye) @ B.T
        z = np.maximum(c[..., 2], .05)
        return np.stack([w / 2 + f * c[..., 0] / z, h * .50 - f * c[..., 1] / z], -1), c[..., 2]

    d = ImageDraw.Draw(img)
    s = .10                                                  # 10 cm floor tiles
    i0, j0 = int(np.floor(look[0] / s)), int(np.floor(look[1] / s))
    for i in range(i0 - 12, i0 + 13):
        for j in range(j0 - 8, j0 + 14):
            q = np.array([[i * s, j * s, 0], [(i + 1) * s, j * s, 0], [(i + 1) * s, (j + 1) * s, 0], [i * s, (j + 1) * s, 0]])
            xy, z = project(q)
            if (z > .1).all():
                d.polygon([tuple(p) for p in xy], fill=(196, 200, 205) if (i + j) % 2 else (233, 235, 238))
    if start is not None:                                    # red start line
        a, za = project(np.array([[start, -.14, .001], [start, .14, .001]]))
        if (za > .1).all():
            d.line([tuple(a[0]), tuple(a[1])], fill=(210, 40, 40), width=3 * SS)
    tri, col = pose(frame, variant)
    light = np.array([.35, -.5, .8])
    light /= np.linalg.norm(light)
    shadow = tri - light * (tri[..., 2:3] / light[2])         # flat shadow on the floor
    sxy, _ = project(shadow)
    mask = Image.new('L', (w, h), 0)
    md = ImageDraw.Draw(mask)
    for p in sxy.tolist():
        md.polygon([tuple(v) for v in p], fill=70)
    img.paste((30, 34, 40), (0, 0), mask)
    d = ImageDraw.Draw(img)
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-15
    n[((eye - tri[:, 0]) * n).sum(1) < 0] *= -1              # light the side we see
    shade = .38 + .55 * np.clip(n @ light, 0, 1) + .12 * np.clip(n @ -fwd, 0, 1)
    rgb = np.clip(col * shade[:, None], 0, 255).astype(int)
    xy, z = project(tri)
    order = np.argsort(-z.mean(1))
    for p, c in zip(xy[order].tolist(), rgb[order].tolist()):
        d.polygon([tuple(v) for v in p], fill=tuple(c))
    img = img.resize((width, height), Image.LANCZOS)
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, width, 66], fill=(255, 255, 255))
    d.text((12, 8), label, font=font(19), fill=(20, 20, 20))
    if start is not None:
        moved = (frame[0] - start) * 100
        d.text((12, 36), 'moved forward: %+.1f cm' % moved, font=font(20), fill=(170, 30, 30))
    return img


def compose(job):
    clip, k, path = job
    title, panels = CLIPS[clip]
    data = np.load(os.path.join(HERE, 'motion.npz'))
    fps = int(data['fps'])
    img = Image.new('RGB', (W, H), (255, 255, 255))
    pw = W // len(panels)
    for i, (key, label) in enumerate(panels):
        fr = data[key]
        k0 = min(k, len(fr) - 1)
        air = key.startswith('air')
        start = None if air else float(fr[0, 0])
        a, b = max(0, k0 - fps // 2), min(len(fr), k0 + fps // 2 + 1)
        smooth = fr[a:b, :2].mean(0)                          # camera follows, without copying the shake
        look = np.array([0, 0, .24]) if air else np.array([smooth[0], smooth[1], CAMERA[clip][1]])
        if k >= len(fr):
            label += ': FELL %.1f s' % (len(fr) / fps)
        img.paste(panel(fr[k0], pw - 4, H - 90, look, label, start, MODEL.get(key, ''), CAMERA[clip][0]), (i * pw + 2, 56))
    d = ImageDraw.Draw(img)
    d.text((14, 12), title, font=font(26), fill=(10, 10, 10))
    d.text((14, H - 28), 'Physics simulation with assumed motor flaws, not a recording of a real robot. '
           'Real speed (x1).  t = %.1f s' % (k / fps), font=font(17), fill=(90, 90, 90))
    img.save(path + '.part', 'PNG')
    os.replace(path + '.part', path)             # a half-written frame is never kept


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--preview', action='store_true')
    ap.add_argument('--clip', type=int, choices=range(1, len(CLIPS) + 1))
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    data = np.load(os.path.join(HERE, 'motion.npz'))
    fps = int(data['fps'])
    if a.preview:
        for c in range(len(CLIPS)):
            compose((c, 7 * fps, os.path.join(OUT, 'preview_clip%d.png' % (c + 1))))
        return
    if not shutil.which('ffmpeg'):
        raise SystemExit('ffmpeg is missing')
    with Pool(max(1, os.cpu_count() - 4)) as pool:
        for c in ([a.clip - 1] if a.clip else range(len(CLIPS))):
            tmp = os.path.join(OUT, 'frames%d' % (c + 1))
            os.makedirs(tmp, exist_ok=True)
            n = max(len(data[k]) for k, _ in CLIPS[c][1])
            jobs = [(c, k, os.path.join(tmp, '%04d.png' % k)) for k in range(n)]
            pool.map(compose, [j for j in jobs if not os.path.exists(j[2])], chunksize=2)   # resumes after a cut
            subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(fps), '-i',
                            os.path.join(tmp, '%04d.png'), '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '22',
                            os.path.join(OUT, 'clip%d.mp4' % (c + 1))], check=True)
            shutil.rmtree(tmp)
            print('clip %d done' % (c + 1), flush=True)
    clips = [os.path.join(OUT, 'clip%d.mp4' % (i + 1)) for i in range(len(CLIPS))]
    if all(os.path.exists(c) for c in clips):
        lst = os.path.join(OUT, 'list.txt')
        open(lst, 'w').write(''.join("file '%s'\n" % os.path.basename(c) for c in clips))
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', lst,
                        '-c', 'copy', os.path.join(OUT, 'robot.mp4')], check=True)
        os.remove(lst)
        print('wrote video/robot.mp4')


if __name__ == '__main__':
    main()
