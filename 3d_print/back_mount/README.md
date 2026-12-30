# Back mount for LiDAR, arm and other add-ons

The robot keeps its original shape. A slotted plate is clamped to the top cover, and each add-on has its own plate that bolts onto the slots.

| File | Print | PLA |
|---|---|---|
| `1_back_plate.stl` | 1, stays on the robot | 23 g |
| `2_clamp_plate.stl` | 1, goes inside, under the cover | 14 g |
| `6_top_cover_with_holes.stl` | 1, replaces `Cover_Top_80.stl` (same shape, holes added) | 46 g |
| `3_lidar_plate_RPLIDAR_C1.stl` | for the LiDAR | 16 g |
| `4_arm_plate_ALVE-X.stl` | for the ALVE-X arm | 45 g |
| `5_universal_plate.stl` | for anything else, M3 holes every 10 mm | 21 g |

Print settings: 3 walls, 25% infill. The files already lie flat side down, and plates 1 to 5 need no supports. Weights are calculated, not from a slicer.
If `Cover_Top_80.stl` is already printed, use the back plate as a drilling guide: six 3.4 mm holes and the wire opening.

## Screws

- Back plate: 6 flat-head M3x12 and 6 M3 nuts
- Each add-on plate: 4 flat-head M3x10 and 4 M3 nuts
- LiDAR: 4 M2.5x6, from below. Not longer: its holes are only 4 mm deep
- Arm: 4 M4x12 screws and 4 M4 nuts. The nuts press into the arm plate from below

## Assembly

1. Press 6 M3 nuts into the clamp plate, nuts facing down.
2. Put the back plate on the cover and the clamp plate inside it, then tighten the 6 screws. The longer end of the back plate, measured from the wire opening, points to the rear.
3. Slide M3 nuts into the two channels from the ends, then fit the cover on the robot.
4. LiDAR: screw it to its plate first, then bolt the plate onto the sliding nuts.
5. Arm: the base covers the plate's screws, so press the 4 M4 nuts into the plate, bolt the plate onto the sliding nuts, then screw the arm's base on top.

LiDAR alone: put it in the middle. Arm alone: near the middle, with the front bolts at the rear end of the front slots.
LiDAR with the arm: slide the arm 28 mm forward and put the LiDAR at the rear. The arm's base then blocks about 55 degrees of the LiDAR's view to the front.

## The ALVE-X arm

- Base: 125 x 125 mm, four 4.5 mm holes on a 100 x 100 mm square (measured in `Robot - Base.stl`)
- Filament: 502 g (321 g black, 182 g orange), or 578 g with 15% waste. Same settings as above, calculated
- Weight: about 0.8 kg, assuming five 55 g motors and two 14 g motors. The arm's files don't name the motors
- Total height with the arm raised: about 51 cm
- To recalculate: `python3 scripts/back_mount/arm_weight.py`

## Not checked yet

- The strength of the cover with a real arm pulling on it. The mount is held by the 2 mm top cover.
- Walking with the arm on a real floor. In simulation it walks, but the leg motors work close to their limit: see `scripts/sim_test/README.md`.
- The LiDAR holes come from the size drawing on the Waveshare shop page. Measure your LiDAR before printing.

To rebuild: `snap run blender -b --factory-startup -P scripts/back_mount/build.py`
