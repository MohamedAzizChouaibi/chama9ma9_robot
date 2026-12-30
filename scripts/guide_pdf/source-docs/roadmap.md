# Robot dog roadmap: from first print to autonomous

**Updated 28 Dec 2026:** 80% robot with a back mount for the LiDAR and the ALVE-X arm, and an improved walk.

**The battery does not fit as planned.** The shortened body has 90 mm between the inner shoulder plates, and a 3S 2200 mAh pack is usually about 105 mm long. Before buying, find a pack that fits (measure it), or design a mount on the body. A smaller pack gives less walking time.

Dec 24, 2026 · @shu

## The path

Ten stages take you from the first printed part to a robot that maps a room and walks to a goal by itself. You learn each topic by using it on the robot, starting with the fit tester.

*Diagram: Five phases, each opened by a test the robot passes (Roadmap · 5 phases, 4 gates)*

Build · stages 1 to 4, 6–9 weeks · Print, wire one servo, wire twelve, assemble · 3D printing, electronics, battery safety, ESP32, kinematics\
Gate: stands for five minutes\
Walk · stage 5, 3–5 weeks · Crawl, slow trot, balance from the IMU · Gaits, sensor fusion, feedback control\
Gate: walks 3 m, four times out of five\
Connect · stages 6 and 7, 6–9 weeks · Move control to ROS 2, build a matching simulation · Linux, ROS 2, MuJoCo, Gazebo, servo modelling\
Gate: simulated and real walks are similar\
Learn · stage 8, 6–10 weeks · Train a walking policy and try it on the robot · Reinforcement learning, PPO, sim-to-real transfer\
Gate: learned policy walks 3 m, or keep the hand-written gait\
Autonomy · stages 9, 10, 9–14 weeks · Map a room, walk to a goal, follow a spoken instruction · SLAM, Nav2, computer vision, VLA models

In total that is about 30 to 47 weeks at 8 hours a week. This is a rough estimate for a beginner with an ordinary laptop, not a measured figure. Waiting for parts and repairs can add to it.

Parts and limits are in the [cahier des charges](https://github.com/MohamedAzizChouaibi/chama9ma9_robot/blob/main/docs/cahier-des-charges.pdf), which groups the hardware into three purchases. Buy each group only when you reach its stage here:

| Purchase | Main parts | Buy at roadmap stage | Robot weight (kg) |
| --- | --- | --- | --- |
| 1 | Servos, ESP32, PCA9685, MPU-6050, battery, converters | 1 and 2 for the test parts, 3 for the rest | 1.98 |
| 2 | Raspberry Pi 5, camera | 6 | 2.07 |
| 3 | RPLIDAR C1, joint feedback parts | 8 or 9 | 2.23 |
| Option | ALVE-X arm: PLA, 7 motors, second PCA9685, third XL4016 | after 5 | 2.87, or 3.08 with the LiDAR |

## What this robot can and cannot do

This robot can realistically walk slowly on flat floor, map a room and go to a point by itself. It is too weak to run or jump. In simulation it can carry the ALVE-X arm, with the leg motors close to their limit.

| Limit | What it means | What to do about it |
| --- | --- | --- |
| Little spare strength | In simulation the improved trot used 4.8 to 5.6 kg·cm on average at the busiest knee, 6.1 to 7.5 with the arm, with peaks at the 11 kg·cm stall torque | Keep the body at 176 mm, keep the weight under 2.4 kg without the arm, rest the servos |
| No feedback from the MG996R | The controller sends an angle and never learns whether the leg got there | Use an IMU for body tilt first. Later, add a feedback wire inside each servo (stage 8) |
| Small onboard computer | A Raspberry Pi class board can run ROS 2 and a small walking policy, but not a full VLA model at a useful speed | Run large models on another machine and send only short commands to the robot |

The torque figures come from the MuJoCo test in `scripts/sim_test`. That test assumes the gear play and ignores plastic flex and heating, so the real robot will do worse.

## Build it: stages 1 to 4

These stages end with a robot that stands by itself. While parts print, start the Linux and Python basics and the first MuJoCo exercise from stage 7, which need no hardware.

### Stage 1: Print and fit

**Learn:** slicer settings, tolerances, measuring with calipers.

1. Buy one MG996R (180° version) and one 25T metal disc before buying all twelve.
2. Print `FitTester_MG996R.stl` and fit the servo and disc to it. The part dimensions are typical values, not measured on your servo.
3. If the disc height is off by up to 1 mm, use the printed shims. For any other mismatch, change the constants in `refit_parts.py`.
4. Print one complete leg and move it by hand. Then print the other three, the body, and the feet in TPU. If you want the LiDAR or the arm later, print `6_top_cover_with_holes.stl` instead of `Cover_Top_80.stl`.
5. Weigh every part and write the values down. The simulation needs them later.

**Done when:** one leg moves through its full range by hand without rubbing.

### Stage 2: Electronics and battery safety

**Learn:** voltage, current, resistance, power, soldering, using a multimeter, fuses, buck converters.

Read these rules before connecting a battery:

- Never connect the 3S LiPo directly to the servos. It is 12.6 V when full, and the servos get 6.0 V from the converters.
- Put a 15 A main fuse next to the battery, a 10 A fuse on each servo supply, and a main switch you can reach while the robot moves.
- Set each converter to 6.0 V with a multimeter **before** a servo is attached.
- Join all grounds: battery, converters, ESP32, servo board and Raspberry Pi.
- Check polarity twice. A reversed LiPo destroys electronics at once.
- Charge with a balance charger set to 3S, on a surface that cannot burn, and stay with it.
- Stop using the pack at 3.3–3.5 V per cell (about 10 V in total). Store it near 3.8 V per cell (11.4 V).
- Never use or charge a swollen or damaged pack.

Then, on the bench with one servo:

1. Practise soldering on scrap wire and check each joint with the multimeter.
2. Move the servo from the ESP32 with 6 V from a converter, not from the ESP32 pin.
3. Measure its current at rest, moving, and while you resist it gently. Do not hold it stalled.

**Test the servo before buying the other eleven.** Fix a 10 cm arm to it and briefly lift 0.8 kg at 6.0 V. If it cannot, the full robot will probably not walk, so try another shop’s servo first. If you want the arm later, look for 1.0 kg.

**Done when:** you can predict the current of one servo and explain where the fuse goes and why.

### Stage 3: Twelve servos

**Learn:** PWM, I2C, C++ on the ESP32, current budgets, calibration.

1. Connect the PCA9685 board to the ESP32 and drive one servo through it, then three, then all twelve: left legs on one converter, right legs on the other.
2. Feed servo power through wiring sized for the current. Do not send all twelve servos through the board’s small power terminal.
3. Start the servos one after another. Twelve stalled servos could draw 30 A, and six could draw 15 A, while an XL4016 converter is an 8 A part.
4. For each servo, record the pulse width at two known angles and store the calibration table in the ESP32.
5. Limit every joint in firmware to the URDF range: roll ±45°, hip pitch −60 to 120°, knee −130 to 20°.
6. Add a stop command, and make the robot sit down and switch its servos off if commands stop arriving.

**Done when:** all twelve servos follow a slow test motion for five minutes and no converter, wire or servo gets too hot to touch.

### Stage 4: Assemble and stand

**Learn:** joint frames, trigonometry, forward and inverse kinematics.

1. Mount each servo at the middle of its joint range, then fit the disc.
2. Hang the robot from a string or put it on a box, so the feet are off the ground for every first test.
3. Write the leg inverse kinematics: from a foot position to three angles. From the URDF, the thigh is 86 mm between joints and the shin is 93 mm to the foot mount.
4. Compare your angles with the simulated standing pose at 176 mm: roll −0.10 left and 0.10 right, pitch 0.72, knee −1.26 rad.
5. Lower it to the ground, rise slowly to 176 mm, then shift the body in all directions.

**Done when:** it stands for five minutes with servos you can still touch, and moves its body 2 cm each way without falling.

## Make it walk: stages 5 to 7

The robot first walks from hand-written motion, with no AI. That gait stays useful as the safe fallback for everything after it.

### Stage 5: First steps

**Learn:** gaits, support polygon, sensor fusion, feedback control (PID).

1. Read the MPU-6050 and combine its gyroscope and accelerometer into roll and pitch angles.
2. Program a crawl first: one foot in the air at a time, body shifted over the other three.
3. Then try the slow trot, where diagonal legs move together. Use the improved walk: 50 mm steps, feet lifted 22 mm, 0.6 s per step, each foot on the ground 70% of the time, feet 10 mm behind the hips, and a foot swing that starts and stops smoothly. Begin with 20 mm steps (about 50 mm/s) and lengthen them.
4. Use roll and pitch to correct the body angle while walking.
5. Send commands from the laptop over Wi-Fi: forward, turn, stop.

**Done when:** it walks 3 m on flat floor five times, at least four of them without falling.

**Option: add the ALVE-X arm.** Do this only after the robot passes the test above.

1. Print the back plate, clamp plate and arm plate from `3d_print/back_mount`, and follow the README there.
2. Give the arm its own 6.0 V converter, its own fuse and a second PCA9685 board.
3. Stand the robot still and move the arm slowly through its whole range. Watch the top cover for bending.
4. Walk with the arm folded, using the trot. In simulation the crawl is shakier with the arm and fell in 2 of 12 tries.

### Stage 6: ROS 2

**Learn:** Linux, nodes, topics, services, parameters, launch files, TF, ros2\_control, RViz.

1. Install ROS 2 Jazzy on Ubuntu 24.04 on the laptop and do the official beginner tutorials.
2. Open the project’s ROS URDF in RViz and move the joints with sliders. It has not been tested in ROS yet, so expect small fixes.
3. Write three nodes: joystick to velocity, velocity to joint angles (your gait), and joint angles to the ESP32.
4. Add the Raspberry Pi 5 on its own 5 V converter and connect it to the ESP32 by USB. The Pi thinks, and the ESP32 keeps the servo timing and safety limits.
5. Record a walk with `ros2 bag` and replay it.

**Done when:** a standard `cmd_vel` message drives the robot, and RViz shows the same pose as the real one.

The pose in RViz is the commanded one, because the servos do not report where they are.

### Stage 7: Simulation

**Learn:** rigid-body physics, contacts, friction, actuator models, measuring a real system.

1. Load the URDF in MuJoCo, which runs on an ordinary laptop, and replay your walking gait. There is one model for each setup: alone, LiDAR, arm, and both. `scripts/sim_test` already runs the improved walk.
2. Replace the estimated masses with the ones you weighed in stage 1.
3. Film one real servo making a step move. Measure its delay, speed and overshoot, then tune the simulated servo until both curves match.
4. Correct the weight of the Pi, camera, LiDAR and arm in the models, and check that the robot still trots.
5. Use Gazebo Harmonic when you need simulated lidar and ROS 2 together, for stage 9.

**Done when:** the same gait gives a similar speed and body tilt in simulation and on the floor.

## Make it learn and navigate: stages 8 to 10

Reinforcement learning (RL) improves how the robot walks. Navigation decides where it goes. A vision-language-action (VLA) model links spoken goals to actions. You can do stage 9 with the hand-written gait, so a difficult stage 8 does not block it.

### Stage 8: Reinforcement learning

**Learn:** rewards, policies, PPO, domain randomization, sim-to-real transfer.

1. Do the first units of the Deep RL course, then train cartpole in mjlab.
2. Train the built-in Unitree Go1 task, to see a working quadruped setup before changing the robot.
3. Put your robot in the simulator with the servo model from stage 7. Reward tracking a slow speed, low torque and smooth motion.
4. Vary mass, friction, servo strength and delay during training, so the policy does not depend on one exact robot.
5. Export the policy to ONNX and run it on the Pi. Test on the stand first, then on the floor with a hand ready to catch it.

**The missing feedback is the hard part.** Most published walking policies read every joint angle, and this robot cannot. There are two ways around it:

| Option | How it works | Trade-off |
| --- | --- | --- |
| A. No joint sensing (start here) | The policy sees only the IMU, the speed command and its own past actions | No hardware work. In [one 2026 study](https://arxiv.org/pdf/2607.26434), a $300 Mini Pupper 2 walked with the IMU as its only real sensor input, using a policy with memory (LSTM) and a measured servo delay |
| B. Read the servo’s own sensor | Open each servo, solder a wire to its potentiometer and read it with the ESP32 | Gives real joint angles. [One builder](https://hackaday.io/project/205079-tny-360-high-speed-closed-loop-quadruped-platform/log/247361-the-twitchy-leg-syndrome-and-the-op-amp-solution) did this on 12 MG996R servos, but the legs twitched until each had a small op-amp buffer |

For option B, try one spare servo first. Use an ADC1 pin, because the ESP32 [cannot use ADC2 while Wi-Fi is on](https://docs.espressif.com/projects/esp-faq/en/latest/software-framework/peripherals/adc.html).

Expect the first policies to fail on the real robot. The learned gait may never beat your hand-written one on these motors, and you will still have learned the full method.

**Done when:** a learned policy walks 3 m on the real floor without falling, and you can compare it with the stage 5 gait.

### Stage 9: Autonomous navigation

**Learn:** odometry, SLAM, localization, path planning, computer vision.

1. Bolt the RPLIDAR C1 to the back mount with its printed plate, then repeat the stage 7 weight check. Without the arm it sits in the middle. With the arm it sits behind it, and about 55 degrees to the front are blocked.
2. Estimate movement by matching lidar scans (rf2o) and take heading from the IMU. There are no wheels to count, so the usual wheel odometry does not exist here.
3. Drive by joystick and build a map with slam\_toolbox. Body tilt spoils a flat scan, so walk slowly and drop scans taken at a large tilt.
4. Set up Nav2 with a maximum speed matching the real robot. Start at 0.05 m/s, so crossing a 4 m room takes about 80 seconds. In simulation the robot reaches 0.12 m/s or more.
5. Add the camera and a small object detector to recognise a few things, such as a person or a ball.

**Done when:** you click a point on the map, and it walks around an obstacle and stops within 30 cm of the point, four times out of five.

At that point the robot is autonomous.

### Stage 10: Language and VLA

**Learn:** vision-language models, imitation learning, datasets, fine-tuning.

A VLA takes camera images and an instruction, and outputs robot actions. Most are trained on arms, so none will control this robot’s legs out of the box.

1. **Language to goal.** Run a vision-language model on a PC or in the cloud. It receives a camera image and “go to the chair”, and may answer only with a short list: forward, turn left, turn right, stop, or a map point.
2. **Keep control on the robot.** Nav2 and the walking gait carry out the command. If Wi-Fi drops or the answer is not on the list, the robot stops.
3. **Train a real VLA separately.** Fine-tune SmolVLA with LeRobot on a public arm dataset. This teaches the method without risking the robot.
4. **Optional research project.** Record your own drives (image, instruction, command) and fine-tune a small model to output those commands.

Step 1 copies the split used by [NaVILA](https://arxiv.org/html/2412.04453v2), where a VLA writes commands such as “turn right 30 degrees” and a separate policy moves the legs. NaVILA’s model has 8 billion parameters and ran at about 1 image per second on an RTX 4090, which is why it cannot run on the Pi.

**Done when:** you say “go to the chair” and it does, with every command visible in the ROS log.

## Versions to install

Use ROS 2 Jazzy on Ubuntu 24.04 on both the laptop and the Pi, and keep it for the whole project.

| Tool | Choice | Why |
| --- | --- | --- |
| ROS 2 | Jazzy, [supported to May 2029](https://endoflife.date/ros-2) | Lyrical (May 2026) is newer and lasts to 2031, but [one builder](https://discourse.openrobotics.org/t/ros2d2-ros-2-on-a-full-size-r2-d2-replica-raspberry-pi-lidar-no-wheel-encoders/59920) had to patch the lidar odometry package for it |
| Gazebo | Harmonic | The [recommended match](https://gazebosim.org/docs/all/ros_installation) for Jazzy |
| Physics on the laptop | MuJoCo | Needs no GPU, and this robot’s URDF already loads in it |
| RL training | [mjlab](https://github.com/mujocolab/mjlab) 1.6.0 on Google Colab | Training needs an NVIDIA GPU. [Free Colab](https://research.google.com/colaboratory/faq.html) sessions last up to 12 hours, and a GPU is not guaranteed |
| VLA | [LeRobot](https://pypi.org/project/lerobot/) 0.7.1 with [SmolVLA](https://huggingface.co/lerobot/smolvla_base) | At about 450 million parameters, it is small enough to fine-tune on one consumer GPU |

Isaac Lab is the well-known alternative for RL, but Isaac Sim 6.3 lists an RTX 4080 with 16 GB of video memory and 32 GB of RAM as its [minimum](https://docs.isaacsim.omniverse.nvidia.com/6.3.0/installation/requirements.html). Skip it unless you have that machine.

## Where to learn each topic

Use each link when you reach its stage. All are free.

| Stage | Resource | What it gives you |
| --- | --- | --- |
| 2 | [SparkFun: how to solder](https://learn.sparkfun.com/tutorials/how-to-solder-through-hole-soldering/all) | Tools, technique, checking a joint |
| 2 | [SparkFun: how to use a multimeter](https://learn.sparkfun.com/tutorials/how-to-use-a-multimeter) | Measuring voltage, current and resistance |
| 2 | [HobbyKing: LiPo safety](https://hobbyking.com/blog/lipo-battery-safety-storage-discharge-guide) | Charging, storage and cutoff voltages |
| 3 | [Random Nerd Tutorials: ESP32 servo](https://randomnerdtutorials.com/esp32-servo-motor-web-server/) | First servo code, controlled from a browser |
| 3 | [Adafruit: PCA9685 guide](https://learn.adafruit.com/16-channel-pwm-servo-driver.md?view=all) | Wiring, power and code for the servo board |
| 4 | [SpotMicroAI: kinematics](https://spotmicroai.readthedocs.io/en/next/kinematic/) | Leg and body kinematics in Python, on a similar robot |
| 6 | [Ubuntu: command line for beginners](https://ubuntu.com/desktop/docs/en/24.04/tutorial/the-linux-command-line-for-beginners/) | Enough Linux to use ROS 2 |
| 6 | [ROS 2 Jazzy tutorials](https://docs.ros.org/en/jazzy/Tutorials.html) | The official beginner path |
| 7 | [MuJoCo Python guide](https://mujoco.readthedocs.io/en/3.10.0/python.html) | API guide, with a tutorial notebook for Colab |
| 8 | [Hugging Face Deep RL course](https://huggingface.co/learn/deep-rl-course/unit0/introduction) | Theory and practice, 3–4 hours a week per unit. It is lightly maintained, so skip unit 7 |
| 8 | [mjlab: cartpole tutorial](https://mujocolab.github.io/mjlab/main/source/tutorials/cartpole.html) | Building and training your first task |
| 8 | [Open Duck Mini: sim-to-real notes](https://raw.githubusercontent.com/apirrone/Open_Duck_Mini/refs/heads/v2/docs/sim2real.md) | How a small-servo walking robot was matched to its simulation |
| 9 | [Nav2 setup guide for Jazzy](https://docs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/gazebo/) | Every input Nav2 needs, in order |
| 9 | [Foxglove: LeKiwi with Nav2](https://foxglove.dev/blog/autonomous-navigation-with-lekiwi-and-nav2) | A full mapping and navigation example on a small robot |
| 10 | [Hugging Face robotics course](https://huggingface.co/learn/robotics-course) | Robot learning basics. The RL and foundation model units are not out yet |
| 10 | [SmolVLA article](https://huggingface.co/blog/smolvla) | How a small VLA works and how to fine-tune it |

Every page here opened when checked, except the ROS 2 tutorials, whose site blocks automated checks.
