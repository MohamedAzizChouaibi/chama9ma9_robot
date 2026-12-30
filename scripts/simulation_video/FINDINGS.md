# 80% robot, simulation results (28 Dec 2026). No real motor was measured.

12 MG996R leg motors, original robot shape, add-ons on a back mount. Motor flaws are assumed. 16 random robots per case,
two ways of modelling gear play (ranges), different floors. Typical motor strength: 11 kg.cm.

| Robot | Weight | Speed, earlier walk | Speed, improved walk | Body shake, improved | Leg motors near their limit |
|---|---|---|---|---|---|
| Alone | 1.98 kg | 5.2 to 8.9 cm/s | 12.4 to 14.6 cm/s | 20 to 22 deg/s | 8 to 13% of the time |
| LiDAR | 2.23 kg | 5.6 to 9.4 | 12.4 to 14.9 | 18 to 23 | 9 to 12% |
| Arm | 2.87 kg | 5.5 to 10.0 | 12.4 to 14.6 | 14 to 20 | 21 to 30% |
| Arm and LiDAR | 3.08 kg | 4.0 to 9.7 | 11.3 to 13.9 | 18 to 26 | 31 to 39% |

- Earlier walk: 40 mm step, 18 mm lift. Improved: 50 mm step, 22 mm lift, feet 70% of the time on the ground, 10 mm further back, smooth swing.
- Weak motors (8 kg.cm) with the arm: earlier walk 7 of 16 robots walked, improved walk 16 of 16. At 5.5 kg.cm, 0 of 16.
- The arm's motors are assumed (five of 55 g, two of 14 g). The arm is folded while walking.
- The video shows gear-play model A, the slower one. In each case it shows a middle robot out of 12, not the best or worst.
- Not covered: heat, bending plastic, uneven floors. Nothing has been test-printed.
- The planned 2200 mAh battery (about 105 mm) does not fit the 90 mm space between the shoulder plates.
