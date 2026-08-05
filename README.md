# Dual-Arm Visual Tracking

Simulation of **visual-guided dual-arm synchronization using decentralized control**, built on ROS 2 Jazzy and Gazebo Harmonic.

Two manipulators share a simulated world but exchange no state:

- **Robot A — UR5** grasps an ArUco-marked cube and moves it through a repeating circular / Lissajous pattern in front of Robot B.
- **Robot B — FR3** tracks the cube using nothing but its own wrist-mounted camera, servoing continuously to hold the marker centred at a fixed standoff.

The only coupling between the arms is **optical**. Robot B receives no information about Robot A's path, joint states or timing — so the tracking you observe is a direct measure of the visual servoing loop, not of any shared coordination.

---

## The simulated cell

### Robot A — UR5

Object handling and motion generation, with a Robotiq 2F-85 two-finger parallel gripper at the tool flange.

<p align="center">
  <img src="images/UR5_1.png" width="270">
  <img src="images/UR5_2.png" width="270">
  <img src="images/UR5_3.png" width="270">
</p>

### Robot B — FR3

Vision-only tracking. A 7-DOF Franka Research 3 with a camera in place of a gripper at the tool flange, giving an eye-in-hand configuration in which the sensor frame moves rigidly with the arm.

<p align="center">
  <img src="images/FR3_1.png" width="270">
  <img src="images/FR3_2.png" width="270">
  <img src="images/FR3_3.png" width="270">
</p>

The camera is modelled on an Intel RealSense D435 — 640 × 480 RGB, 45° horizontal FOV, 60 Hz — and is the **sole** perception input for Robot B.

### The tracked object

A 70 mm rigid cube carrying a single 65 mm ArUco marker (`DICT_4X4_50`), leaving a 2.5 mm quiet zone for reliable detection. The marker centroid gives the object's lateral position in frame; its apparent size gives distance.

<p align="center">
  <img src="images/ArUcoCube_1.png" width="340">
  <img src="images/ArUcoCube_2.png" width="340">
</p>

Cube friction is tuned rather than left at defaults — Gazebo combines the friction of both contacting surfaces, so the cube's declared value caps the effective coefficient at the gripper pads. Without it, the cube slips out of the grasp under the accelerations of the trajectory.

---

## 1. Requirements

### Tested environment

| Component | Version |
|---|---|
| OS | Ubuntu 24.04 LTS |
| ROS 2 | Jazzy Jalisco |
| Gazebo | Harmonic (`gz sim` 8.11) |
| MoveIt | MoveIt 2 (Jazzy) |
| Qt | Qt 6 |
| OpenCV | 4.x with `opencv_contrib` ArUco module |

A GPU is not required, but Gazebo's camera sensor renders at 60 Hz — software rendering will run, though the servoing loop will be slower than nominal.

### System dependencies

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-desktop \
  ros-jazzy-moveit \
  ros-jazzy-ros-gz \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-controller-manager \
  ros-jazzy-cv-bridge \
  ros-jazzy-tf2-ros \
  qt6-base-dev \
  python3-colcon-common-extensions \
  python3-rosdep
```

---

## 2. Build

Clone the repository and build from its root. Only `src/` is tracked — the generated `build/`, `install/` and `log/` directories are recreated by the build below.

```bash
git clone <repository-url> dual_arm_ws
cd dual_arm_ws

# Resolve any remaining package dependencies
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y

# Build
colcon build

# Source the result (required in every new terminal)
source install/setup.bash
```

---

## 3. Running the simulation

A single launch file brings up the entire system:

```bash
source install/setup.bash
ros2 launch dual_arm_sim_bringup simulation.launch.py
```

This starts Gazebo, both robot stacks, both MoveIt planning stacks, the perception and control nodes, and the operator GUI.

### Start-up is staged — wait for it

Bring-up is deliberately sequenced, because MoveIt needs a live robot state before it can initialise and the controllers need the planning stacks to be reachable:

| Time | What starts |
|---|---|
| t = 0 s | Gazebo, world frame, both robot descriptions, controller spawners, the cube |
| t = 10 s | `move_group` planning stacks for both arms |
| t = 15 s | Arm controllers, differential IK, visual servoing node, **operator GUI** |

**The GUI window appears about 15 seconds after launch.** Wait for it before interacting — buttons pressed earlier will log a "service not available" warning and do nothing.

---

## 4. Operating the system

The GUI is the single point of operator interaction. It has four controls:

<img src="images/GUI.png" alt="Operator GUI" width="560">

| Control | Effect |
|---|---|
| **PICK OBJECT** | UR5 opens the gripper, approaches the cube, grasps it, and returns home holding it in view of the FR3. The button then becomes **DROP OBJECT** — pressing it again reverses the sequence. |
| **START TRAJECTORY** | UR5 executes the circular + Lissajous pattern while holding the cube. Becomes **STOP TRAJECTORY**, which cancels the running motion mid-execution. |
| **START VISUAL SERVOING** | FR3 moves to its `ready` pose, switches from position to velocity control, and begins tracking. Becomes **STOP VISUAL SERVOING**. |
| **RESET UR5** / **RESET FR3** | Stops the arm's current motion and returns it home (UR5) or to `ready` (FR3). Each arm resets independently. |

### Recommended sequence for a first run

1. **PICK OBJECT** — wait for the UR5 to grasp the cube and return home. The marker face now points at the FR3's camera.
2. **START VISUAL SERVOING** — the FR3 moves to its ready pose, then holds the marker centred. Enabling this runs a planned move first, so the button takes a few seconds to re-enable.
3. **START TRAJECTORY** — the UR5 begins the pattern. The FR3 should now track the cube continuously, keeping it centred in frame and at roughly constant apparent size.
4. Press **STOP TRAJECTORY**, then **DROP OBJECT** to place the cube back.

Steps 2 and 3 are independent commands to independent subsystems — the order is a convenience, not a handshake. Starting the trajectory first also works; the FR3 will simply acquire the marker when servoing is enabled.

### What good tracking looks like

- The marker stays near the centre of the FR3's camera view throughout the pattern.
- Apparent marker size stays close to constant, meaning standoff distance is being held (nominally ~1.17 m).
- The arm holds still rather than jittering when the cube is momentarily stationary — a deadband suppresses small residual corrections.
- If the marker leaves the field of view, the FR3 **stops** rather than continuing on its last command, and resumes when the marker reappears.

---

## 5. Package layout

| Package | Responsibility |
|---|---|
| `dual_arm_interfaces` | Custom action, service and message definitions shared across the system |
| `dual_arm_controller` | UR5 motion controller, FR3 mode manager, differential IK service |
| `dual_arm_visual_servoing` | ArUco detection and the image-based visual servoing loop |
| `dual_arm_gui` | Qt operator control panel |
| `dual_arm_sim_bringup` | Gazebo world, spawning, launch sequencing, ROS–GZ bridge |
| `ur5_description`, `ur5_moveit_config` | Robot A model and MoveIt 2 configuration |
| `franka_description`, `franka_moveit_config` | Robot B model and MoveIt 2 configuration |

Decentralisation is enforced structurally: every Robot A node lives under the `/ur5` namespace and every Robot B node under `/fr3`, including separate `move_group` and `controller_manager` instances. No cross-namespace subscription exists — verifiable by inspecting the running ROS graph rather than by taking the claim on trust.

---

## 6. Troubleshooting

**GUI buttons do nothing, warnings about services not available.**
The application nodes start 15 s after launch. Wait for full bring-up.

**Controller spawner times out.**
On slower machines Gazebo may not be ready when the spawners run. The spawners are configured with a 60 s timeout; if it still fails, relaunch.

**The cube slips out of the gripper during the trajectory.**
Cube friction is tuned specifically to survive the accelerations of the pattern. If the model has been edited, check that the elevated friction coefficient is still declared — Gazebo combines both contacting surfaces, so the cube's value caps the effective friction at the gripper pads.

**A cube stays welded to the gripper after a crash.**
The UR5 controller publishes a detach request over Gazebo transport at start-up, so simply relaunching clears a cube left attached by a previous run.

**FR3 does not move when servoing is enabled.**
The trajectory and velocity controllers claim the same joint interfaces and cannot both be active. Confirm the switch occurred:
```bash
ros2 control list_controllers -c /fr3/controller_manager
```
`fr3_arm_velocity_controller` should be `active` while servoing.

**Shutting down.** `Ctrl-C` in the launch terminal. If a Gazebo server survives:
```bash
pkill -f 'gz sim'
```

---

## 7. License

Licensed under the Apache License 2.0 — see [LICENSE.txt](LICENSE.txt).

The `ur5_description` and `franka_description` packages redistribute robot
meshes and URDFs from Universal Robots, Robotiq, PAL Robotics and Franka
Robotics, under their own licenses. See
[THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md) for full attribution.

---

**Author:** Darsh K Thakkar — darshkthakkar@gmail.com
