# navpromini_manipulation

Autonomous mobile manipulation package for the **NavProMini Mobile Manipulator** (differential drive base + SO101 6-DOF robotic arm + gripper wrist camera).

Adapted from the mobile manipulation architecture and patterns in [turtlebot3-lime-isaac-sim](https://github.com/an-robotics/turtlebot3-lime-isaac-sim) (Tutorials 13 "Pick and Place" and 16 "Tidy Room").

---

## Features

- **Photorealistic 3D YCB Object Assets**:
  - Replaces generic primitive shapes with authentic textured 3D models from the YCB Object and Model Set (`011_banana`, `013_apple`, `024_bowl`, `025_mug`, `006_mustard_bottle`).
  - Realistic mass, moments of inertia, friction, and high-resolution textures.
  - Secondary fallback testing objects (`tray_red`) also available.
- **Authentic Lime Room Simulation Arena**:
  - 6m $\times$ 5m room environment with orange arena obstacles (`Pillar`, `Crate`, `Divider`).
  - West wall charging dock ($x = -1.82\text{m}$, $y = 0.0\text{m}$) with exact $0.18\text{m}$ docked spacing ($x = -1.64\text{m}$).
- **Coordinated Mobile Manipulation Pipeline**:
  - Long-range transit between stations via Nav2 `NavigateToPose`.
  - Centimetre-accurate closed-loop odometry approach for floor grasping without costmap distortion or collision.
  - Automatic fallback to autonomous closed-loop odometry waypoint navigation if Nav2 is not active.
- **SO101 6-DOF Arm Kinematics & Orientation**:
  - Top-down floor grasp with horizontal gripper finger span across the banana body (`wrist_roll = -1.571 rad`).
  - Pre-calibrated Playground world targets:
    - `banana` $\to$ $(0.80, -0.12, 0.02\text{m})$
    - `bowl` $\to$ $(1.00, 0.40, 0.02\text{m})$
    - `mug` $\to$ $(0.70, 0.18, 0.04\text{m})$
    - `bottle` / `mustard_bottle` $\to$ $(0.95, -0.38, 0.095\text{m})$
    - `banana2` $\to$ $(2.70, -1.70, 0.02\text{m})$ (behind Pillar)
    - `banana3` $\to$ $(1.60, 2.05, 0.02\text{m})$ (behind Divider)
    - `red_cube` $\to$ $(0.75, -0.25, 0.02\text{m})$
    - `red_tray` $\to$ $(1.00, 0.58, 0.015\text{m})$
  - Clean lifecycle states: `IDLE` $\to$ `NAVIGATING` $\to$ `APPROACH` $\to$ `PRE_GRASP_INSPECT` $\to$ `DESCEND` $\to$ `GRASP` $\to$ `LIFT` $\to$ `DUAL_VERIFY` $\to$ `CARRY` $\to$ `PLACE` $\to$ `RELEASE` $\to$ `RETRACT` $\to$ `DOCKING` $\to$ `DOCKED`.
- **Gripper Wrist Camera Perception**:
  - Integrated sensor (`/arm/wrist_camera/image_raw`) mounted 35mm forward with $-90^\circ$ pitch to directly view the gripper jaws and floor workspace.
  - Real-time HSV color detection (yellow, blue, red) for target verification.
- **Dual Grasp Verification**:
  1. **Physical Resistance**: Checks `/joint_states` for gripper position stoppage (`gripper > 0.035 rad`). An empty gripper closes completely to `0.0 rad`.
  2. **Visual Confirmation**: Inspects the center of the wrist camera image after lifting to confirm target color signature is held between the jaws.
  - If grasp fails, the arm retracts cleanly, backs off, and logs a clear warning without attempting false deposits.
- **Full Autonomous Docking Return**:
  - Navigates from destination back to dock staging (`x = -0.90\text{m}, y = 0.0\text{m}`).
  - Reverses straight into the charging contacts at `x = -1.64\text{m}` with lateral closed-loop stabilization holding `y = 0.0\text{m}` and `yaw = 0.0 rad`.

---

## Quickstart

### 1. Launch Simulation
```bash
ros2 launch navpromini_gazebo gazebo.launch.py \
  world_name:=playground \
  use_arm:=true \
  use_rviz:=true
```

### 2. Launch Navigation & Manipulation Executive

You can run navigation and manipulation in either of two ways:

#### Option A: All-in-One Launch (starts Nav2 stack + Manipulation node)
```bash
ros2 launch navpromini_manipulation manipulation.launch.py use_sim_time:=true start_navigation:=true
```

#### Option B: Standalone Terminals
**Terminal 2 — Nav2 Navigation:**
```bash
ros2 launch navpromini_navigation navigation.launch.py map_name:=playground use_sim_time:=true
```
**Terminal 3 — Manipulation Node:**
```bash
ros2 launch navpromini_manipulation manipulation.launch.py use_sim_time:=true
```

---

### 3. Run Example Missions

#### One-Command Mission (Adapted from turtlebot3-lime-isaac-sim):
```bash
# Default: Pick Banana -> Place into Fruit Bowl -> Return to Dock & engage contacts
ros2 run navpromini_manipulation mission

# Pick Red Apple into Fruit Bowl:
ros2 run navpromini_manipulation mission --target apple --destination bowl

# Pick Banana 2 (behind Pillar) into Fruit Bowl:
ros2 run navpromini_manipulation mission --target banana2 --destination bowl

# Pick Mug or Mustard Bottle:
ros2 run navpromini_manipulation mission --target mug --destination bowl
ros2 run navpromini_manipulation mission --target bottle --destination bowl
```
*(Runs full autonomous cycle: Undock $\to$ Navigate to Object $\to$ Inspect via Wrist Camera $\to$ Floor Grasp $\to$ Dual Verify $\to$ Fold to Carry $\to$ Navigate to Bowl $\to$ Deposit $\to$ Return to Dock $\to$ Reverse into Contacts).*

#### CLI Client Commands:
```bash
# Full Mobile Pick-and-Place:
ros2 run navpromini_manipulation manipulation_client --action pick_and_place --target banana --destination bowl
ros2 run navpromini_manipulation manipulation_client --action pick_and_place --target apple --destination bowl

# Pick only:
ros2 run navpromini_manipulation manipulation_client --action pick --target apple

# Place only:
ros2 run navpromini_manipulation manipulation_client --action place --destination bowl

# Arm presets:
ros2 run navpromini_manipulation manipulation_client --action home
ros2 run navpromini_manipulation manipulation_client --action ready
```

---

## ROS 2 Interfaces

- **Subscribed Topics**:
  - `/manipulation/command` (`std_msgs/msg/String`): Action commands (e.g. `pick_and_place banana bowl`).
  - `/odom` (`nav_msgs/msg/Odometry`): Mobile base telemetry.
  - `/joint_states` (`sensor_msgs/msg/JointState`): Arm telemetry.
  - `/arm/wrist_camera/image_raw` (`sensor_msgs/msg/Image`): Gripper camera image.
- **Published Topics**:
  - `/cmd_vel` (`geometry_msgs/msg/Twist`): Base navigation velocity commands.
  - `/arm/joint_goals` (`std_msgs/msg/Float64MultiArray`): 6-DOF joint command vector (`[pan, shoulder, elbow, wrist_flex, wrist_roll, gripper]`).
  - `/manipulation/status` (`std_msgs/msg/String`): JSON status stream (`state`, `is_running`, `robot_pose`).
