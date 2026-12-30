# Walking test in MuJoCo (28 Dec 2026)

Run `python robot_test.py` for the tables (one to two minutes, also saved in `results.json`) and `python video.py out.mp4` for the video. Needs `mujoco`, `numpy`, `pillow` and `ffmpeg`.

Every robot copy gets random faults: 2 degrees of gear play, slow response (30 to 50 ms), weaker motors, horn errors, different floor grip. Gear play is modelled in two ways, A and B; the real robot is probably between them. These faults are assumed, not measured on a real MG996R.

## Results, typical MG996R (11 kg.cm)

Ranges are model A to model B, 8 robots each.

| | Weight | Speed, earlier walk | Speed, improved walk | Body shake, earlier | Body shake, improved | Leg motors near their limit, improved |
|---|---|---|---|---|---|---|
| Alone | 1.98 kg | 52 to 89 mm/s | 124 to 146 mm/s | 28 to 40 deg/s | 20 to 22 deg/s | 8 to 13% of the time |
| LiDAR | 2.23 kg | 56 to 94 | 124 to 149 | 24 to 37 | 18 to 23 | 9 to 12% |
| Arm | 2.87 kg | 55 to 100 | 124 to 146 | 14 | 14 to 20 | 21 to 30% |
| Arm and LiDAR | 3.08 kg | 40 to 97 | 113 to 139 | 15 | 18 to 26 | 31 to 39% |

"Near their limit" counts the time any leg motor is above 90% of its stall torque.

## How strong must the motors be?

Robots that walked, out of 16. Improved walk unless noted.

| Real motor strength | Alone | LiDAR | Arm | Arm and LiDAR |
|---|---|---|---|---|
| 11 and 9.4 kg.cm | 16 | 16 | 16 | 16 |
| 8 kg.cm | 16 | 16 | 16 | 16 |
| 8 kg.cm, earlier walk | 16 | 16 | 7 | 1 |
| 7 kg.cm | 16 | 16 | 12 | 9 |
| 5.5 kg.cm | 15 | 7 | 0 | 0 |

## Current and battery

| | Leg motors, average | Walking time |
|---|---|---|
| Alone | 6.5 to 7.4 A | 23 to 26 min |
| LiDAR | 6.9 to 7.7 A | 19 to 21 min |
| Arm | 9.0 to 10.3 A | 16 to 19 min |
| Arm and LiDAR | 9.5 to 11.1 A | 14 to 16 min |

This assumes 2.5 A at stall, 80% of a 24.4 Wh battery, 88% efficient converters and 9 W for the Pi and LiDAR. The arm's own motors are not counted, so the real time with the arm is shorter.

Standing still: no jitter in the legs. The gripper tip drifts about 9 mm from gear play (model B).

## Improved walk

| Setting | Earlier | Improved |
|---|---|---|
| Step length | 40 mm | 50 mm |
| Foot lift | 18 mm | 22 mm |
| Step time | 0.6 s | 0.6 s |
| Share of the time each foot is on the ground | 62% | 70% |
| Foot position under the hips | centred | 10 mm further back |
| Foot swing | constant speed | starts and stops smoothly |

The first steps on the real robot should be shorter: 20 mm steps gave 53 to 70 mm/s, and all 24 robots walked. The slow crawl is worse with the arm: 2 of 12 fell.

Lifting the feet to 28 mm without the other changes made many robots fall.

## Not covered

Heat, battery voltage drop, bending plastic, the strength of the cover under the arm, uneven floors and electrical twitching. Test one real motor first.
