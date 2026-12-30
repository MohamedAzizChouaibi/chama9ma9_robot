# SpotMicro v2 refitted for MG996R servos

## Motor
MG996R, **180° version** (the 360° version spins continuously and cannot hold a joint angle). 12 needed. Shops seen 24 Dec 2026:

| Shop | Stock shown |
|---|---|
| [2B Trading](https://2btrading.tn/robotique/5010-servomoteur-pro-996r-mg996-180.html) | not shown, page has an add-to-cart button |
| [Souilah Electronique](https://souilah-electronique.tn/moteurs/144-338-servomoteur-pro-mg996r.html) | 25 on the category page; choose 180° |
| [Didactico](https://didactico.tn/produit/servomoteur-mg996/) | in stock |

Also 12 x [25T metal disc](https://2btrading.tn/accueil/3038-disque-metallique-25t-pour-servomoteurs-mg995-mg996.html). The parts assume the common 20 mm disc: 4 holes M3 on a 14 mm circle, hub 9 mm x 2 mm. The shop does not list dimensions, so measure it.

## Print FitTester_MG996R.stl first
No shop or datasheet gave a dimensioned drawing of the ears and shaft. These values are typical for this servo size, not measured on yours:

| Dimension | Value used |
|---|---|
| Body length x width | 40.7 x 19.7 mm (datasheet) |
| Ear hole spacing | 49.5 x 10 mm |
| Shaft centre to midpoint of ear holes | 10.2 mm |
| Underside of ears to hub-side face of disc | 14.5 mm |

If the last value differs by up to 1 mm, use the shims under the ears. For anything else, edit the constants at the top of `scripts/redesign/refit_parts.py` and run `python refit_parts.py <original STL folder> <existing output folder>` (needs trimesh, manifold3d, shapely, scipy, mapbox_earcut).

## 80% size (26 Dec 2026)

| Length | Full | Now |
|---|---|---|
| Thigh (hip to knee) | 108 mm | 86 mm |
| Shin (knee to foot) | 116.5 mm | 93 mm |
| Front hips to rear hips | 184.5 mm | 147.6 mm |

Only plain stretches are squeezed (`scripts/redesign/shrink.py`). Motor seats, ears, disc mounts, screw holes on the legs, sides and covers were compared with the full-size parts and are the same. On the baseplate the electronics holes keep their size but sit closer together. The knee has slightly more grazing contact than before, so it may need light sanding. Nothing has been test-printed.

**Battery:** 90 mm between the inner shoulder plates. A 3S 2200 mAh pack (usually about 105 mm) does not fit.

## What changed
The original seats were made for the JX PDI-HV5523MG (48.5 mm hole spacing).

| Part | Change |
|---|---|
| L/R HindLimb | Pocket widened from 40.5 to 41.5 mm, holes moved, servo posts 3 mm longer, disc mount for M3 |
| L/R MidLimb | Servo holes moved, knee arm-horn pocket filled and replaced by a disc pocket |
| L/R MidLimbCover | Servo screw holes enlarged, tab trimmed |
| L/R Wrist | Servo holes moved |
| F_O and B_I Shoulder | Disc mounts for M3 |

Everything in `stl_unchanged` is the original file. The side plates, baseplate and covers are now in `stl_modified` with `_80` in the name. The Fusion file (.f3d) was not updated. The cover edges and end caps already touch neighbouring parts slightly in the original; sand if they rub.

Print quantities: 2 each of L/R HindLimb, MidLimb, MidLimbCover and Wrist; 2 Chassis_Side_80; 4 Foot (TPU); 1 of each other part. With the back mount, `6_top_cover_with_holes` replaces `Cover_Top_80`.
Hardware: 48 M3 screws for the servo ears (self-tapping), 48 M3x6 countersunk for the discs (threaded disc assumed), 8 bearings 5x16x5 mm (625ZZ, inferred from the pocket size).

## Can it carry itself?
The plain model weighs 1.88 kg: 740 g printed, 660 g servos, 48 g discs, 430 g assumed for battery, controller, 6 V regulators, wiring and screws. The chosen electronics add 105 g, so the tests use 1.98 kg.

Improved walk in MuJoCo: 50 mm step every 0.6 s, feet lifted 22 mm, on the ground 70% of the time, 10 mm behind the hips, body 176 mm.

| Typical servos, two ways of modelling gear play | Weight | Speed | Speed with the earlier walk |
|---|---|---|---|
| Alone | 1.98 kg | 124 to 146 mm/s | 52 to 89 mm/s |
| LiDAR | 2.23 kg | 124 to 149 mm/s | 56 to 94 mm/s |
| ALVE-X arm | 2.87 kg | 124 to 146 mm/s | 55 to 100 mm/s |
| Arm and LiDAR | 3.08 kg | 113 to 139 mm/s | 40 to 97 mm/s |

- Servo flaws are assumed, not measured. 16 random robots per case, different floors.
- Alone, all 16 still walked with 7 kg.cm servos, near their limit about half of the time. At 5.5 kg.cm, 15 of 16 walked.
- With the arm, all 16 walked at 8 kg.cm, 12 at 7 kg.cm and none at 5.5 kg.cm.
- Use a separate 6 V supply. One servo can draw 2.5 A when stalled, so 12 could draw 30 A at worst. Never connect a 2S LiPo directly.
- More results: `scripts/sim_test/README.md`.

## Back mount (28 Dec 2026)
The robot keeps its original shape. The top cover gets holes, and two plates clamp it from both sides. The LiDAR and the ALVE-X arm each have a plate that bolts on top. Parts, screws and weights: `3d_print/back_mount/README.md`.

## URDF
- `spotmicro_mg996r.urdf`: relative mesh paths (PyBullet, MuJoCo, viewers)
- `spotmicro_mg996r_ros.urdf`: `package://` paths for ROS 2
- `_lidar`, `_arm` and `_arm_lidar` versions of both: the same robot with the back mount and add-ons. The LiDAR's laser frame is `laser`. All arm names start with `arm_`.
- Plain robot: 12 revolute joints, 17 links. Metres, kg, radians. X forward, Y left, Z up. All zero = legs straight down.
- Limits: roll ±45°, pitch -60 to 120°, knee -130 to 20°. Knee is negative when bent. Mount each servo so its mid position matches the middle of its range.
- Effort 1.08 N.m (stall at 6 V), speed 6.16 rad/s (0.17 s/60°).
- Standing pose (left / right): roll -0.10 / 0.10, pitch 0.72, knee -1.26 rad.
- Collision shapes are simplified boxes and cylinders. Masses are estimates; weigh the parts and correct them. The arm's motors are assumed: five of 55 g and two of 14 g.
- The plain model was checked in MuJoCo and yourdfpy. The add-on models load in MuJoCo and pass ROS's `check_urdf`. None was run in ROS, Gazebo or PyBullet.

## License
The ZIP has no license file. The design is listed on Thingiverse as "SpotMicro v2"; check its license before sharing.
