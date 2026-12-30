"""Makes robot_simulation_video.mp4 and robot_simulation.zip in the main folder. Run record.py and render.py first."""
import os, glob, shutil, zipfile
H = os.path.dirname(os.path.abspath(__file__))
R = os.path.dirname(os.path.dirname(H))
V = R + '/robot_simulation_video.mp4'
shutil.copyfile(H + '/video/robot.mp4', V)
F = {n: H + '/' + n for n in ('render.py', 'motion.npz', 'motion_info.txt', 'FINDINGS.md')}
F.update({'tests/' + n: H + '/' + n for n in ('record.py', 'harness.py')})
F.update({'PROMPT.md': R + '/video_prompt.md', 'reference/robot_reference.mp4': V})
F.update({'scripts/redesign/' + n: R + '/scripts/redesign/' + n for n in ('shrink.py', 'walk.py', 'sim.py', 'source_arm.urdf')})
F['scripts/sim_test/robot_test.py'] = R + '/scripts/sim_test/robot_test.py'
for f in glob.glob(R + '/simulation/**', recursive=True):
    if os.path.isfile(f):
        F[os.path.relpath(f, R)] = f
with zipfile.ZipFile(R + '/robot_simulation.zip', 'w', zipfile.ZIP_DEFLATED) as z:
    for n, f in sorted(F.items()):
        z.write(f, n)
print(len(F), 'files,', round(os.path.getsize(R + '/robot_simulation.zip') / 1e6, 1), 'MB')
