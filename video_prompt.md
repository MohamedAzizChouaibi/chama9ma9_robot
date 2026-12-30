I attached robot_simulation.zip. It is my 3D-printed robot dog (SpotMicro at 80% size, 12 MG996R servos) with a finished
physics simulation. A LiDAR or my ALVE-X robotic arm can sit on its back. Please unzip it and make me a video that shows
how the robot walks alone, with the LiDAR and with the arm: its speed, its shaking, and when it falls.

What is inside:
- render.py          draws the video from motion.npz with the real robot meshes (numpy + Pillow + ffmpeg only)
- motion.npz         the robot's motion, frame by frame, computed with MuJoCo (motion_info.txt says which runs)
- reference/         the video this package already produces, so you know the starting point
- FINDINGS.md        the test results and their limits
- simulation/        URDF models (alone, LiDAR, arm, both) and meshes
- tests/, scripts/   the physics code (needs mujoco; only needed if you change the motion)

Do this:
1. Run `python3 render.py --preview` and look at the pictures.
2. Improve the look so it feels more real (better lighting, smoother surfaces, wood or tile floor, soft shadows,
   a second close-up camera on one leg). Keep the robot's shape, size and colours from the meshes.
   Do not redesign the robot, the arm or the LiDAR.
3. Render with `python3 render.py --clip 1`, then 2, 3, 4 (one at a time, it resumes if cut off),
   then `python3 render.py` to join them. Give me the MP4 to download.

Rules (important, I use this to decide what motors to buy):
- Do not invent, exaggerate or speed up any movement. All motion must come from motion.npz, played at real speed.
  Do not add fake shaking or camera shake. If you slow something down, write "slow motion" on screen.
- Keep the labels that say this is a simulation with assumed motor flaws and not a real robot.
- One robot falls in clip 3 (weak motors, earlier walk). Keep that, it is a real result of the test.
- If you want a new situation, change the settings in tests/record.py and run the physics again (pip install mujoco).
  If you cannot install it, tell me; do not animate it by hand.
- Do not show me a result you have not looked at: check frames from every clip first.
