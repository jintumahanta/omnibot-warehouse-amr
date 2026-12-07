# OmniBot: a holonomic warehouse AMR, from CAD to autonomous mapping

I designed a four-wheel omnidirectional warehouse robot end to end: a Fusion 360 CAD model
with real parts, motor and electrical sizing, a wiring design, and a ROS 2 / Gazebo
simulation generated from that CAD, in which the wheels drive the robot through friction.
In simulation it explores and maps an unknown warehouse on its own and runs pickup and
drop-off missions with Nav2. All results are measured against ground truth.

<p align="center"><img src="docs/images/cad_iso.png" width="720"></p>

| | |
|---|---|
| **Autonomous mapping** | **96.1 %** of an unknown 14 × 10 m warehouse mapped in **151 s**, walls within 5.1 cm on average |
| **Delivery missions** | **24 / 24** trips succeeded (12 omni + 12 car-like) with wheel physics, SLAM and an EKF fusing wheel odometry with a noisy gyro |
| **Omni vs car-like** | **53 % less turning** and **2.6× closer stops** (3.3 cm vs 8.7 cm true error, 95 % intervals do not overlap) |
| **Drive test** | all 7 moves within 0.2 cm and 0.1° of the command |
| **Robot** | 5.74 kg, 360 mm octagon, 4 × 100 mm omni wheels at 45°, Pololu 37D 30:1 motors, Raspberry Pi 5 + ESP32, RPLIDAR C1 |

**Contents:** [The robot](#the-robot) · [Sizing](#motor-and-electrical-sizing) ·
[Wiring](#wiring) · [Simulation](#simulation) · [Results](#results) · [Run it](#run-it) ·
[Design decisions](#design-decisions-and-what-went-wrong) · [Limitations](#limitations)

## The robot

| Top | Front | Side |
|---|---|---|
| ![top](docs/images/cad_top.png) | ![front](docs/images/cad_front.png) | ![side](docs/images/cad_side.png) |

The whole design lives in one Python file (`cad/OmniBot/omni_spec.py`). A Fusion 360 script
builds the assembly from it in one run: 33 components and 209 bodies, coloured, with wheel
joints, exports (STEP, f3d, images) and a self-check. Fusion's volumes and centres of mass
matched my analysis model within **0.32 % and 0.35 mm**, with **0 interferences**.

* **Chassis:** 4 mm aluminium base plate and 3 mm top deck (360 mm octagon) on four
  standoffs, with lightening and cable holes. 20 mm ground clearance.
* **Wheels:** 100 mm double-row omni wheels. 16 rubber rollers per wheel, each a barrel whose
  profile is an arc of the wheel's own circle, so the wheel stays round. Each roller turns on a
  2.4 mm steel pin held at both ends by wedge-shaped lugs in the hub.
  <img src="docs/images/wheel_closeup.png" width="620">
* **Drive:** Pololu 37D 30:1 gearmotors with 64 CPR encoders, on L-brackets and cradles,
  wheels at 45° (X layout).
* **Electronics:** 3S 5000 mAh LiPo, two Cytron MDD10A drivers, 15 A fuse, E-stop button and
  relay, Raspberry Pi 5 (ROS 2), ESP32 (wheel speed loops), 5 V / 5 A buck converter, IMU,
  RPLIDAR C1 on a riser, front status LED.
* **Mass properties:** 5.74 kg, centre of gravity 57 mm above the floor and centred. It would
  only tip over above about 25 m/s², far beyond anything navigation asks for.

Details: [`cad/README.md`](cad/README.md).

## Motor and electrical sizing

I compared four gear ratios against the worst manoeuvre (1 m/s² with a 3 kg payload, 0.5 m/s
while turning at 1.5 rad/s) at the lowest battery voltage (10.5 V).

<img src="docs/images/motor_selection.png" width="620">

* **30:1 chosen.** It reaches 28 rad/s against the 19.6 rad/s needed (with 20 % reserve) and has a
  torque safety factor of 3.1. 50:1 and 70:1 are too slow on a low battery.
* **A higher ratio is not automatically more torque.** The motor rotor's inertia is felt N² times
  larger at the wheel. At 50:1 the wheel needs 0.51 N·m just to accelerate, against 0.38 N·m at 30:1.
* **Runtime** is about 1.9 h when driving 60 % of the time (4.2 h standing). Peak current is 8.2 A,
  so I used a 15 A fuse and 16 AWG main wiring. Encoder resolution is 0.16 mm of travel per count.
* **The first motor model was too optimistic.** My original simulation used a 0.15 s time
  constant. With the real motor and the robot's mass it is 0.37 s.

Script and assumptions: `cad/analysis/electrical.py`.

## Wiring

![wiring](docs/images/wiring_diagram.png)

The E-stop opens a relay that cuts **motor power only**, so the Pi and ESP32 stay on and can
report the stop. The ESP32 also senses the E-stop and zeroes its outputs. The encoders need at
least 3.5 V, so they run on 5 V and go through level shifters to the 3.3 V ESP32. The full pin map,
wire gauges, grounding and bring-up order are in [`hardware/WIRING.md`](hardware/WIRING.md).

## Simulation

| Warehouse (Gazebo Harmonic) | Robot at a drop-off marker |
|---|---|
| ![warehouse](docs/images/gazebo_warehouse.jpg) | ![marker](docs/images/gazebo_robot_at_marker.jpg) |

* **Robot generated from the CAD.** The URDF, meshes, masses and inertias are written by
  `cad/analysis/ros_export.py`. The motor rotor's inertia through the gearbox is added to each
  wheel.
* **Wheel physics.** Each wheel grips along its rolling direction and slides along its axle,
  which is what the free rollers do. Each wheel joint has a torque-limited PI speed loop like
  the ESP32 firmware.
* **Odometry from measured wheel speeds.** Wheel odometry is computed from the simulated wheel
  speeds and fused with the noisy IMU gyro in a `robot_localization` EKF. No slip noise is added
  to the wheels, so on this flat floor wheel odometry is nearly exact (drive test: within
  0.2 cm); the localisation error in the results comes mainly from SLAM scan matching. Gazebo's
  exact pose is used only to score results.
* **Navigation.** `slam_toolbox` builds the map. Nav2 runs with the MPPI controller in Omni mode,
  or DiffDrive for the "locked" (car-like) comparison. The sensor model is the RPLIDAR C1:
  500 points per turn, 12 m, 10 Hz.
* **Missions.** A mission runner sends pickup and drop-off goals and logs time, path, turning, the
  true stop error and the localisation error of every trip.
* **Autonomous exploration.** The robot drives to frontiers (the edges between mapped and
  unknown space) until none are left, then drives home. It saves the map and scores it against
  the warehouse layout in the world file.

```mermaid
flowchart LR
    MR["mission runner / explorer"] -- "NavigateToPose" --> NAV["Nav2: planner + MPPI"]
    NAV -- "/cmd_vel" --> KIN["kinematics_node: inverse kinematics, wheel-limit scaling"]
    KIN -- "/wheel_*_cmd" --> BR["ros_gz_bridge"]
    BR <--> GZ["Gazebo: wheels with roller friction + PI torque loops"]
    BR -- "/joint_states" --> KIN
    KIN -- "/wheel/odom" --> EKF["robot_localization EKF"]
    BR -- "/imu" --> EKF
    EKF -- "/odom, odom to base_link" --> NAV
    BR -- "/scan" --> SLAM["slam_toolbox"]
    SLAM -- "/map, map to odom" --> NAV
    BR -. "/odom_gt (scoring only)" .-> MR
```

## Results

### Autonomous mapping of an unknown warehouse

<img src="docs/images/exploration_map_vs_truth.png" width="620">

| Free floor mapped | Outlines seen | Wrongly marked free | Wall error (mean / 95 %) | Time | Path | Goals |
|---|---|---|---|---|---|---|
| **96.1 %** | 90.5 % | 0.95 % | 5.1 cm / 15 cm | 151 s | 34.5 m | 12 (0 failed) |

Red lines are the true walls and shelves. The error grows towards the east shelves, which is
odometry drift; SLAM loop closure is switched off. My first exploration run stopped after
7 seconds without moving, because the first SLAM map is speckled. I rebuilt that map from the
result picture, reproduced the failure offline, fixed the planner, and the map is now a
regression test (`test/test_frontier.py`).

### Deliveries: omnidirectional vs car-like (wheel physics, 12 trips each)

Mean ± standard deviation [95 % confidence interval], scored against Gazebo's true pose:

| Mode | Succeeded | Time (s) | Turning (deg) | TRUE stop error (cm) | Robot's own estimate (cm) | Localisation error (cm) |
|---|---|---|---|---|---|---|
| omni | 12/12 | 20.2 ± 2.8 | 167 ± 25 | **3.3 ± 1.9 [2.1, 4.5]** | 1.1 ± 0.3 | 2.7 ± 1.7 |
| locked | 12/12 | 17.9 ± 2.2 | 357 ± 33 | **8.7 ± 1.3 [7.9, 9.5]** | 8.9 ± 1.1 | 1.5 ± 0.8 |

* The omni robot turned about **53 % less** and stopped **2.6× closer**.
* **An earlier claim of mine was wrong.** In my first version (kinematic base, perfect
  odometry) I measured the stop with the robot's own SLAM pose and reported 10× closer
  (0.9 cm vs 9.3 cm). Measured against the truth, the omni robot's 1.1 cm "belief" is really
  3.3 cm.
* **Localisation error is largest** on the legs that slide down the long aisle to pickup B
  (3.6–5.7 cm). My explanation, not yet tested: a corridor gives the LiDAR little to fix the
  position along it.
* **The car-like robot is still faster** (18.6 s vs 21.0 s on full legs), and its final heading
  error is slightly smaller (5.3° vs 6.6°).
* **What the comparison measures.** The locked config changes the MPPI motion model (Omni →
  DiffDrive) and also the critic set (adds PathAngle and PreferForward, drops Twirling, tighter
  GoalAngle), which a car-like robot needs. The difference is therefore drive type plus the
  tuning that goes with it, not drive type alone.
* **About the confidence intervals.** The 12 trips per mode repeat the same four legs, so they
  are not fully independent samples; the intervals are best read as approximate.

Data: `docs/results/` (drive test, missions v1 and v2, summaries).

## Run it

Needs ROS 2 Jazzy and Gazebo Harmonic (tested on Ubuntu 24.04 under WSL2):

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-slam-toolbox ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup ros-jazzy-xacro ros-jazzy-rviz2 ros-jazzy-robot-localization
mkdir -p ~/omni_ws/src && cd ~/omni_ws/src
git clone https://github.com/jintumahanta/omnibot-warehouse-amr.git omni_robot
cd ~/omni_ws && colcon build --packages-select omni_robot --symlink-install
source ~/omni_ws/install/setup.bash

# autonomous mapping, scored against the true floor plan
bash $(ros2 pkg prefix omni_robot)/share/omni_robot/scripts/run_exploration.sh
# drive test + omni and locked deliveries + statistics
bash $(ros2 pkg prefix omni_robot)/share/omni_robot/scripts/run_experiment.sh
```

Step by step: `ros2 launch omni_robot gazebo.launch.py`, then `slam.launch.py`, then
`nav2.launch.py [mode:=locked]`, then `ros2 run omni_robot mission deliver` or
`ros2 run omni_robot explore`. `drive_mode:=velocity` gives the older kinematic base.

CAD: in Fusion 360, Shift+S → add the `cad/OmniBot` folder → Run.

## Design decisions and what went wrong

* **Scale, do not clip, when a wheel saturates.** Clipping wheels one by one changes their ratio
  and bends the path (a 26.6° command became 14.5°). Scaling all four by the same factor keeps
  the direction.
* **One spec file for everything.** The CAD, mass properties, sizing and URDF all read
  `omni_spec.py`, so they cannot drift apart. Fusion checks itself against the analysis model.
* **The wheel friction took three attempts.**
  1. Friction tags on a collision I had named "contact": the converter only applies them to
     collisions whose name contains the link name, so they were silently dropped. The wheels
     gripped in every direction and the robot moved half as far.
  2. The contact written as raw SDF: the collision itself was dropped, so the robot sat on its
     chassis.
  3. A standard collision plus axle-direction friction worked: every drive-test move within
     0.2 cm. An offline URDF checker now catches both earlier mistakes.
* **A physically valid wheel inertia.** Adding the rotor inertia about the axle alone broke the
  triangle inequality. It is added as a thin disc instead.
* **Score against the truth.** The robot's own estimate hid the localisation error (see results).
* **E-stop in hardware.** A relay cuts motor power, independent of software. The sense divider
  is sized so a full battery (12.6 V) gives 3.13 V at the ESP32, not more.

## Limitations

* Everything is simulated; the prototype is not built yet. The floor is perfectly flat, so real
  wheel slip will be higher.
* The wheel model has no individual rollers and no motor back-EMF curve (a 1.2 N·m torque
  limit stands in for it).
* SLAM loop closure is off; exploration is single-robot and greedy (nearest worthwhile
  frontier).
* One warehouse, no moving obstacles.
* Known config issue, found after the runs: `min_y_velocity_threshold` is 0.5 in
  `nav2_params_omni.yaml` (a differential-drive default). Nav2 zeroes measured speed components
  that are not above this threshold before passing them to the controller, so MPPI always saw a
  sideways speed of 0. The robot still strafed (results above), but MPPI started each prediction
  from the wrong speed. The fix is 0.001; the published results were produced with 0.5.
* Nav2 allows 0.5 m/s forward and sideways at once (0.71 m/s), which needs about 20.5 rad/s at
  the busiest wheel, above the 19.6 rad/s cap. The kinematics node scales all four wheels down,
  so the direction is kept and the robot just moves slightly slower.
* Sizing assumptions: 3 kg payload, rolling resistance 0.04, and an estimated rotor inertia
  (not published by Pololu).

## Next

* Build the prototype from `cad/` and `hardware/`, then compare it with the drive test and missions.
* A multi-robot fleet: shared map, task allocation by auction, aisle traffic management.

## Repository layout

```
cad/OmniBot/       Fusion 360 script + design spec (omni_spec.py)
cad/analysis/      mass properties, electrical sizing, URDF/mesh export, offline URDF check
hardware/          wiring diagram + WIRING.md (pin map, gauges, E-stop, bring-up)
omni_robot/        ROS 2 nodes: kinematics, missions, drive test, frontier exploration
launch/ config/    Gazebo, SLAM, Nav2 (omni / locked), EKF, bridge
urdf/ meshes/      robot model generated from the CAD
worlds/ maps/      warehouse world, saved map
scripts/           run_experiment.sh, run_exploration.sh, summarize_results.py
simulation/        standalone Python drivetrain + motor simulation
test/              unit tests (kinematics, odometry, frontiers, scoring)
docs/              images and results
```

MIT licence. Jintumoni Mahanta, Mechanical Engineering, Tezpur University.
