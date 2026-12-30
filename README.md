# chama9ma9_robot

![The robot with its back mount](design_preview/back_mount.png)

Your robot dog: a 3D-printed SpotMicro with 12 MG996R servos (180° version), at **80% size**: legs and body are 20% shorter, motors and their seats are full size.
It keeps its original look. A LiDAR, a robotic arm or your own parts bolt onto a mount on its back.
Everything made for it so far is in this folder. Last updated 28 December 2026.

## Pictures

| With LiDAR | With the ALVE-X arm | With both |
|---|---|---|
| ![Robot with a LiDAR on its back](design_preview/back_lidar.png) | ![Robot with an arm on its back](design_preview/back_arm.png) | ![Robot with an arm and a LiDAR](design_preview/back_both.png) |

**Walking in the simulation:** earlier walk on the left, improved walk on the right, at real speed.

![The robot walking in the simulation](pictures/walking.gif)

| All sides | The 12 motors inside |
|---|---|
| ![The robot from four sides](pictures/robot.png) | ![The 12 motors shown through the body](pictures/servos.png) |

**Size:** full size, 90% and the 80% version used here.

![Side view of the three sizes](pictures/sizes/compare_side.png)

These are computer pictures. The robot has not been built yet.

## Start here

1. Read `docs/robot-dog-friendly-guide.pdf`.
2. Buy 1 servo and 1 metal disc, not all 12.
3. Print `3d_print/stl_modified/FitTester_MG996R.stl` and check that the servo and disc fit.
4. Test that the servo can lift 0.8 kg on a 10 cm arm at 6 V (1.0 kg if you want the arm).
5. Do not buy the battery yet: the planned 2200 mAh pack does not fit the shorter body. See `docs/redesign-notes.md`.

## What is in each folder

| Folder | What it holds |
|---|---|
| `docs` | Friendly guide, cahier des charges, roadmap, and notes about the redesign |
| `3d_print/stl_modified` | New parts, changed to fit the MG996R. Print these |
| `3d_print/stl_unchanged` | Original parts that did not need a change. Print these too |
| `3d_print/back_mount` | Back mount, LiDAR plate and arm plate, with their own README |
| `3d_print/reference` | Models of the servo and disc, only for checking. Do not print |
| `original_design` | Your first SpotMicro files, with the Fusion file (`.f3d`). Full size |
| `simulation` | The robot models (URDF) and their meshes, as a ROS 2 package |
| `scripts` | The Python programs used to make and test everything |
| `pictures` | Pictures and the walking video |
| `design_preview` | Pictures of the back mount (`back_*`) and of older designs that were not chosen |
| `alpha_nemri` | A separate, smaller robot. It has its own repository: [alpha_nemri](https://github.com/MohamedAzizChouaibi/alpha_nemri) |

`robot_simulation_video.mp4` shows the walking tests. `robot_simulation.zip` and `video_prompt.md` are for making a new video from them.

## Three ways to use it

Simulated with typical MG996R motors and the improved walk. No real motor was measured.

| | Weight | Speed | Leg motors near their limit |
|---|---|---|---|
| Alone | 1.98 kg | 124 to 146 mm/s | 8 to 13% of the time |
| With LiDAR | 2.23 kg | 124 to 149 mm/s | 9 to 12% |
| With the ALVE-X arm | 2.87 kg | 124 to 146 mm/s | 21 to 30% |
| With arm and LiDAR | 3.08 kg | 113 to 139 mm/s | 31 to 39% |

The arm needs leg motors of at least 8 kg.cm. Details: `scripts/sim_test/README.md`.

If you use the back mount, print `6_top_cover_with_holes.stl` instead of `Cover_Top_80.stl`.
How many of each part to print, and which screws to buy: see `docs/redesign-notes.md`.

The Fusion file is still the original. The motor and size changes are only in the STL files.
Do not mix old full-size parts with the new ones. The full-size project is not in this repository.

## Robot model (URDF)

In `simulation/spotmicro_mg996r_description/urdf/`:

| Robot | For most tools | For ROS 2 |
|---|---|---|
| Alone | `spotmicro_mg996r.urdf` | `spotmicro_mg996r_ros.urdf` |
| LiDAR | `spotmicro_mg996r_lidar.urdf` | `spotmicro_mg996r_lidar_ros.urdf` |
| Arm | `spotmicro_mg996r_arm.urdf` | `spotmicro_mg996r_arm_ros.urdf` |
| Arm and LiDAR | `spotmicro_mg996r_arm_lidar.urdf` | `spotmicro_mg996r_arm_lidar_ros.urdf` |

Keep the `urdf` and `meshes` folders together, or the robot will have no shape.

To see the robot in 3D:

    pip install yourdfpy
    yourdfpy simulation/spotmicro_mg996r_description/urdf/spotmicro_mg996r.urdf

## Scripts

Install what they need once (from this folder):

    python3 -m venv .venv
    source .venv/bin/activate
    pip install -r scripts/requirements.txt

| Script | What it does |
|---|---|
| `scripts/redesign/build.py` | Makes the changed 3D parts |
| `scripts/redesign/gen.py` | Makes the URDF and meshes. Run `build.py` first |
| `scripts/back_mount/build.py` | Makes the back mount parts. Runs inside Blender |
| `scripts/redesign/gen_addons.py` | Makes the LiDAR and arm models. Run after `gen.py` and the back mount |
| `scripts/sim_test/robot_test.py` | Main walking test: alone, LiDAR, arm, both |
| `scripts/sim_test/video.py` | Makes `pictures/walk_test.mp4` |
| `scripts/simulation_video` | Makes `robot_simulation_video.mp4` and `robot_simulation.zip` |
| `scripts/redesign/sim.py` | Shows the load on the motors when standing |
| `scripts/redesign/t2.py`, `t3.py` | Short walking tests of the plain robot. They use `walk.py`, now with the improved walk |
| `scripts/redesign/shot.py` | Makes the robot pictures |
| `scripts/redesign/refit_parts.py` | Same as `build.py`, but you choose the folders |
| `scripts/weight_test/t2.py` | Older test with extra weight and the old walk. Replaced by `sim_test` |
| `scripts/guide_pdf/render.py`, `build.py` | Make the friendly guide. `build.py` needs Chromium |
| `scripts/guide_pdf/docs_pdf.py` | Makes the PDFs of the cahier des charges and the roadmap |

The other files in `scripts/redesign` are small measuring and checking tools.
New files go to `scripts/redesign/output`, so your parts are not overwritten.
The picture scripts need `libosmesa6`. Run `shot.py` with `MUJOCO_GL=osmesa` in front.

Good to know:

- The old scripts only worked on the computer where they were made. I changed the file paths so they work here. The untouched versions are in `scripts/originals_untouched`.
- `walk.py` is the last version. An earlier version, used for one test in the notes (5.5 kg.cm), was not kept.
- Battery life uses the current from `sim_test/results.json`. The weight list was added up by hand.
- There is no program for the real robot (ESP32) yet.
- `scripts/back_mount/arm_weight.py` needs the ALVE-X arm's own files, which are not in this repository. Give their folder as the first argument. `gen_addons.py` works without them, because the arm's meshes are already in `simulation`.

## License

The base design is "SpotMicro v2" from Thingiverse. Its files came without a license, so check the license there before you share them. See `docs/redesign-notes.md`.
