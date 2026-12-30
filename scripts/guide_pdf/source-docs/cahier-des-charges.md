# Cahier des charges: robot dog

Dec 28, 2026 · @shu

**This version:** 80% size with the original look, a back mount for a LiDAR and an ALVE-X robotic arm, and an improved walk that is about twice as fast in simulation.

The robot is a 3D-printed, 12-servo SpotMicro, built in three stages. It should walk slowly on flat floors, then map a room and navigate it by itself. It is too weak to jump, run or climb stairs. The arm is an option that works close to the limit of the leg motors.

| Stage | What it adds | Robot weight (kg) |
| --- | --- | --- |
| 1. Walking | Body, servos, battery, low-level controller, balance sensor | 1.98 |
| 2. ROS 2 on board | Raspberry Pi 5, camera | 2.07 |
| 3. Autonomous | LiDAR on the back mount, joint position feedback | 2.23 |
| Option: arm | ALVE-X arm on the back mount | 2.87, or 3.08 with the LiDAR |

You also need a 3D printer, a soldering iron, a multimeter and a PC for training. The parts and shops are listed below.

## Goals and requirements

The goal is a small robot dog that ends up autonomous indoors, running ROS 2 with a learned walking policy.

| No. | Requirement | Target |
| --- | --- | --- |
| R1 | Leg motors | 12, available in Tunisia |
| R2 | Structure | Printable in PLA, with TPU feet |
| R3 | Walking | 50 mm/s or more on a flat floor, 5 minutes without falling |
| R4 | Total weight | 2.4 kg or less without the arm, 3.1 kg or less with it |
| R5 | Battery life | 15 minutes or more of walking |
| R6 | Software | ROS 2 Jazzy on Ubuntu 24.04 |
| R7 | Autonomy | Maps one room and reaches a chosen point without help |
| R8 | Learning | Runs a walking policy trained in simulation, on the robot |
| R9 | Safety | Main switch, fuse on each supply, low-battery alarm, servos off if commands stop |
| R10 | Add-ons | LiDAR and arm bolt onto the back mount, the robot keeps its shape |

R3 to R5 are targets set from the simulation, so adjust them after the first real walk. Jazzy is a long-term ROS 2 release. The newer Lyrical is supported for longer, but its packaged LiDAR driver [dates from 2022 and does not list the RPLIDAR C1](https://index.ros.org/p/rplidar_ros/), while the Jazzy one does.

Out of scope: outdoor use, stairs, heavy objects and waterproofing.

## Capabilities

Nothing has been built yet: the walking figures come from simulation, and the rest from what the parts support.

| Ability | From stage | Expectation |
| --- | --- | --- |
| Stand, crouch slightly, lean the body | 1 | Yes. Deep crouches overload the knees |
| Walk on a flat floor | 1 | About 120 to 145 mm/s with typical servo flaws in simulation. Start at 50 mm/s on the real robot |
| Stay level using the balance sensor | 1 | Yes, for small tilts |
| Remote control from a laptop | 1 | Yes, over Wi-Fi |
| Run ROS 2 and stream video | 2 | Yes |
| Run a learned walking policy | 2 | Yes, these networks are small. Expect better results once stage 3 adds joint feedback |
| Recognise objects | 2 | Yes, with a small model at a low frame rate |
| Map a room and navigate it | 3 | Yes, on flat floors. The LiDAR sees one horizontal slice, so it misses low objects and drops |
| Use a robotic arm (option) | After 1 | In simulation it walks with the arm folded and stands steady while the arm swings. Needs strong leg motors |
| Follow spoken or written instructions with a VLA (vision-language-action model) | 3 | Only with the model on a PC or cloud GPU. It picks the direction; the walking policy moves the legs |

### What it cannot do

- **Jump, run, climb stairs or carry a heavy load.** The busiest knee averages 43 to 51% of its maximum torque while walking, and 56 to 68% with the arm, with datasheet-strength motors.
- **Lift heavy things with the arm.** With 200 g in the gripper, the arm motors came close to their limit in simulation.
- **Feel its joints, as delivered.** An MG996R accepts a position command and reports nothing: no position, speed or torque. Stage 3 recovers position only.
- **Run a VLA on board.** In one study, a very small VLA on a Raspberry Pi 4 needed [at least 11 seconds per decision](https://arxiv.org/html/2511.05642v1). The Pi 5 is faster, but not by enough.
- **Train on board.** Reinforcement learning needs a PC or a cloud GPU.
- **Walk for long.** Expect 19 to 26 minutes per charge, 14 to 19 with the arm, and rest the servos when they get hot.

## System architecture

Two computers share the work, so a slow or crashed Raspberry Pi cannot leave the servos uncontrolled.

*Diagram: The Pi plans, the ESP32 drives the servos, and each has its own supply (System architecture, signals and power, all three stages)*

Laptop or cloud GPU · Training, VLA, display\
Raspberry Pi 5 · ROS 2, mapping, policy\
Camera and LiDAR · Stages 2 and 3\
MPU-6050 · Balance sensor\
ESP32 · Servo timing, safety stop\
CD74HC4067 · Reads 12 joints, stage 3\
PCA9685 · Servo signals only\
Left legs · 6 MG996R servos\
Right legs · 6 MG996R servos\
XL4016 at 6.0 V · Own 10 A fuse\
XL4016 at 6.0 V · Own 10 A fuse\
XL4015 at 5.1 V · For the computers\
3S LiPo, 2200 mAh · 15 A fuse, main switch\
Wi-Fi\
USB\
I2C\
position\
signal · power

The arm is not in this diagram. Give it its own 6.0 V converter and 10 A fuse, and a second PCA9685: the legs use 12 of the 16 channels on the first one, and the arm needs 7.

In stage 1 the laptop talks to the ESP32 directly over Wi-Fi. Position feedback comes from both sides of the robot.

### Why these parts

- **Raspberry Pi 5, 4 GB.** Mapping, camera and policy run together on it. A [Raspberry Pi 4, 4 GB](https://hobbystart.tn/product/raspberry-pi-4-model-b-4gb/) runs the same software more slowly.
- **3S battery, not 2S.** A nearly empty 3S pack still gives about 10 V, enough for a steady 6.0 V. A 2S pack falls too close to 6 V.
- **Two servo converters, split left and right.** A walking step uses diagonal legs, so this split shares the load between them.
- **RPLIDAR C1.** A 360° LiDAR available locally. It [weighs 110 g and supports ROS 2](https://www.waveshare.com/rplidar-c1.htm).

### Wiring rules

1. Set each converter with a multimeter before connecting anything: 6.0 V for servos, 5.1 V for the computers.
2. Run servo power from the converters to a distribution board, not through the PCA9685. That board carries signals only.
3. Join all grounds.
4. Start the servos one leg at a time. The XL4016 is an [8 A part with a 10 A internal limit](https://dtsheet.com/doc/1196592/etc-xl4016), and six stalled servos could ask for 15 A.
5. Put the multiplexer output on an ESP32 ADC1 pin (GPIO 32 to 39). [ADC2 does not work while Wi-Fi is on](https://docs.espressif.com/projects/esp-idf/en/v4.2.5/esp32/api-reference/peripherals/adc.html).
6. Buffer each servo’s potentiometer with an op-amp before the multiplexer. A builder who connected 12 MG996R directly to an ESP32 [got twitching legs](https://hackaday.io/project/205079-tny-360-high-speed-closed-loop-quadruped-platform/log/247361-the-twitchy-leg-syndrome-and-the-op-amp-solution), and op-amps fixed it. Keep the ESP32 input below 3.3 V.

## Parts

The shop pages were read in the last quarter of 2026, some from saved copies up to about three months old. Few pages show live stock, so call before you travel.

### Stage 1: walking

| Part | Qty | Where |
| --- | --- | --- |
| MG996R servo, 180° version | 12 | [2B Trading](https://2btrading.tn/robotique/5010-servomoteur-pro-996r-mg996-180.html) |
| 25T metal servo disc | 12 | [2B Trading](https://2btrading.tn/accueil/3038-disque-metallique-25t-pour-servomoteurs-mg995-mg996.html) |
| PLA filament, 1 kg | 2 | [HobbyStart](https://hobbystart.tn/product/creality-ender-pla-filament-noir-1-0kg-1-75mm/) |
| TPU filament, 1 kg (the feet use about 25 g) | 1 | [2B Trading](https://2btrading.tn/filament-resine/9039-filament-creality-tpu-noir-1kg-175mm-.html) |
| 625ZZ bearing, 5 x 16 x 5 mm | 8 | [2B Trading](https://2btrading.tn/cnc-3d-gravure/2765-625zz-roulement-a-billes-.html) |
| ESP32 WROOM-32 board | 1 | [Didactico](https://didactico.tn/produit/carte-developpement-esp-wroom-32/), on order; [Souilah](https://souilah-electronique.tn/modules-et-capteurs/55-module-nodemcu-esp32.html) |
| PCA9685 servo board, 16 channels | 1 | [Souilah](https://souilah-electronique.tn/divers/749-module-pca9685-16-canaux-12-bit-pwm-servo-driver-i2c-interface-pour-arduino-ou-raspberry-pi.html) |
| MPU-6050 balance sensor | 1 | [Didactico](https://didactico.tn/produit/capteur-gyroscope-gy-521/) |
| LiPo battery 3S, 2200 mAh, 35C, XT60 | 1 | [Souilah](https://souilah-electronique.tn/accueil/2164-batterie-lipo-3s-zeee-111v-2200mah-35c-avec-connecteur-xt60.html), last few |
| LiPo balance charger, IMAX B3 Pro | 1 | [Didactico](https://didactico.tn/produit/chargeur-imax-b3-pro/) |
| Low-battery alarm | 1 | [Souilah](https://souilah-electronique.tn/accueil/2078-testeur-de-batterie-lipo-1-8s-avec-buzzer.html) |
| XL4016 converter, 8 A (servos) | 2 | [Didactico](https://didactico.tn/produit/module-xl4016e1/) |
| XL4015 converter, 5 A (computers) | 1 | [Didactico](https://didactico.tn/produit/module-xl-4015-5a/) |
| Main switch, 20 A | 1 | [2B Trading](https://2btrading.tn/commutateurs/7252-interrupteur-a-bascule-12v-20a-12mm-avec-couvercle-rouge-rabattable-de-securite.html) |
| Car blade fuses, [10 A](https://2btrading.tn/fusible/6564-micro-fusible-10a-pour-auto.html) and [15 A](https://2btrading.tn/fusible/6565-micro-fusible-15a-pour-auto.html), with spares | 6 | 2B Trading |
| XT60 plug, with a spare | 2 | [Didactico](https://didactico.tn/produit/connecteur-male-xt60-2/) |
| Silicone wire 18 AWG, per metre | 4 | [2B Trading](https://2btrading.tn/cordon-cable/7314-cable-silicone-fil-flexible-18awg-par-metre.html) |
| Blade fuse holders with wire | 3 | Car parts shop |
| Screws: 48 self-tapping M3, 48 countersunk M3x6 | 1 lot | Hardware shop |
| Jumper wires, servo extensions, prototype board, capacitors | 1 lot | Any electronics shop |

The TPU spool is mostly unused, so a print shop could make the four feet instead.

### Stage 2: ROS 2 on board

| Part | Qty | Where |
| --- | --- | --- |
| Raspberry Pi 5, 4 GB | 1 | [HobbyStart](https://hobbystart.tn/product/raspberry-pi-5-4gb/) |
| Official active cooler | 1 | [Didactico](https://didactico.tn/produit/ventilateur-actif-raspberry-pi5/) |
| microSD card, 64 GB | 1 | [Didactico](https://didactico.tn/produit/carte-memoire-micro-sd-64-go/) |
| Pi camera, 5 MP | 1 | [HobbyStart](https://hobbystart.tn/product/camera-raspberry-5mp-rev-1-3/) |
| Camera cable for the Pi 5, 200 mm | 1 | [Didactico](https://didactico.tn/produit/nappe-camera-csi-mipi-200mm-pour-raspberry-pi5/) |
| Official 27 W supply, for desk work | 1 | [Souilah](https://souilah-electronique.tn/accueil/2001-alimentation-officielle-raspberry-pi-5-27w-usb-c.html) |

### Stage 3: autonomous

| Part | Qty | Where |
| --- | --- | --- |
| RPLIDAR C1, 360°, 12 m | 1 | [Didactico](https://didactico.tn/produit/rplidar-c1-dtof-lidar-360-scanner-laser-12m-10hz-dfr1138/), probably on order |
| CD74HC4067 multiplexer, 16 channels | 1 | [2B Trading](https://2btrading.tn/accueil/6113-cd74hc4067-16-channel-analog-digital-multiplexer-module.html) |
| LM358 op-amp, SMD, one per servo plus 2 spare | 14 | [2B Trading](https://2btrading.tn/circuit/946-lm358-amplificateurs-operationnels-sop-smd.html) |
| Resistors, small boards, LiDAR screws | 1 lot | Any electronics shop |

### Option: ALVE-X arm

The arm bolts onto the back mount in `3d_print/back_mount`. Its own files are not in this project.

| Item | What is known |
| --- | --- |
| Printing | 502 g of PLA (321 g black, 182 g orange), plus about 15% waste |
| Motors | 7. The arm's files do not name them. The weights here assume five MG996R and two small 14 g servos |
| Mount | 4 M4x12 screws and nuts on a 100 x 100 mm square |
| Electronics | Second PCA9685, third XL4016 converter, and a fuse |

The 2 kg of PLA in stage 1 covers the robot, the mount and the arm: about 1.5 kg with 15% waste.

## Weight, strength and battery life

The chosen electronics take the robot from the 1.88 kg assumed in the 3D design to 2.23 kg with the LiDAR. The arm adds about 0.85 kg.

| Item | Weight (g) |
| --- | --- |
| Printed parts, servos and discs, from the 3D design | 1,450 |
| Battery | 190 |
| Two servo converters | 100 |
| Wiring | 70 |
| Screws and bearings | 95 |
| ESP32, servo board, balance sensor, 5 V converter | 43 |
| Switch, fuses, plugs | 35 |
| **Stage 1 total** | **1,983** |
| Raspberry Pi, cooler, camera, cables | 85 |
| LiDAR (110) and its printed mount (53) | 163 |
| **Stage 3 total** | **2,231** |
| ALVE-X arm: printed parts (502) and assumed motors (303) | 805 |
| Arm plate | 45 |
| **Total with LiDAR and arm** | **3,081** |

Most of these are estimates. The small joint feedback boards are not counted. The LiDAR weight is the maker’s figure, and the battery is based on a [similar pack at 193 g](https://hobbyking.com/turnigy-nano-tech-2200mah-3s-25c-lipo-pack-wxt60.html). Weigh each part as it arrives.

### How strong the servos must be

The table shows the improved walk in MuJoCo, 16 robots per case with random faults: loose gears, slow response, uneven motors and different floors.

| Real servo strength (kg.cm) | With LiDAR, 2.23 kg | With arm, 2.87 kg | Arm and LiDAR, 3.08 kg |
| --- | --- | --- | --- |
| 11, datasheet at 6 V | 16 of 16 walk, 124 to 149 mm/s | 16 of 16, 124 to 146 mm/s | 16 of 16, 113 to 139 mm/s |
| 9.4, datasheet at 4.8 V | 16 of 16 | 16 of 16 | 16 of 16 |
| 8 | 16 of 16, runs warm | 16 of 16, runs hot | 16 of 16, runs hot |
| 7 | 16 of 16, runs hot | 12 of 16 | 9 of 16 |
| 5.5 | 7 of 16 | 0 of 16 | 0 of 16 |

With the earlier walk and 8 kg.cm motors, only 7 of 16 walked with the arm and 1 of 16 with arm and LiDAR. The settings of the improved walk are in `scripts/sim_test/README.md`.

MG996R copies vary, so **buy one or two servos and test them before ordering all 12**. Hang a weight on a 10 cm arm at 6.0 V: a servo that cannot lift 0.8 kg is too weak. For the arm, ask for 1.0 kg. The gear play is assumed, and the simulation ignores flexing plastic and heat, so the real robot will do worse.

### Battery life

| Stage | Average power (W) | Walking time (minutes) |
| --- | --- | --- |
| 1 | 45 to 51 | 23 to 26 |
| 3, with LiDAR | 56 to 62 | 19 to 21 |
| 1 with the arm | 62 to 71 | 16 to 19 |
| 3 with the arm | 74 to 85 | 14 to 16 |

This uses 80% of the battery’s 24.4 Wh and assumes servo current rises in line with torque, up to 2.5 A at stall, with the improved walk. It leaves out the arm’s own motors, so the real time with the arm is shorter. It also assumes 88% efficient converters and about 9 W for the Pi, LiDAR and ESP32. Each leg converter averages 3 to 4 A while walking, and 5 to 6 A with the arm, within its 8 A rating. A fall or a jammed leg can exceed that and trip the supply.

## Acceptance tests

A stage is finished when its tests pass, and the next stage’s parts are best bought only then.

| Stage | Test | Pass |
| --- | --- | --- |
| Before 1 | One servo on a 10 cm arm at 6.0 V | Lifts 0.8 kg |
| Before 1 | Print the fit tester with a real servo and disc | Screws, shaft and ears line up |
| 1 | Stand for 5 minutes | No fall, servos can still be touched |
| 1 | Walk 3 m on a flat floor, 5 times | At least 4 without falling |
| 1 | Stop sending commands while it stands on a support | Servos switch off within 1 second |
| 2 | Pi and ESP32 exchange joint commands in ROS 2 | 30 minutes without a dropout or a Pi restart |
| 2 | Walk with a policy trained in simulation | 3 m without falling |
| 3 | Compare measured joint angles with a protractor | Within 3° |
| 3 | Map a room, then go to a chosen point | Arrives within 30 cm, 4 times out of 5 |
| Before the arm | One leg servo on a 10 cm arm at 6.0 V | Lifts 1.0 kg |
| With the arm | Stand still while the arm moves through its whole range | No fall, and the top cover does not bend or crack |
| With the arm | Walk 3 m with the arm folded, 5 times | At least 4 without falling |

## Risks and open points

- **Weak servos** are the biggest risk to the project. The one-servo test above settles it.
- **The battery does not fit as planned.** The shortened body has 90 mm between the inner shoulder plates, and a 3S 2200 mAh pack is usually about 105 mm long. Before buying, find a pack that fits (measure it), or design a mount on the body. A smaller pack gives less walking time.
- **Space inside the body is not checked.** Lay out the battery, converters and Pi against the printed chassis before fixing anything.
- **The back mount is designed but not printed.** It fits in the computer model. The 2 mm top cover has to carry the arm, and its strength is not tested.
- **The arm is heavy for this robot.** Leg motors are near their limit 21 to 39% of the time while walking with it, so they will get hot.
- **The LiDAR sees less with the arm.** The base of the arm blocks about 55 degrees of its view to the front.
- **Opening 12 servos** for joint feedback can damage them. Practise on one, and keep a spare.
- **LiPo batteries can catch fire.** Charge on a non-flammable surface, never unattended, and stop using the robot when the alarm sounds.
