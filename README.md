# wlr01_description: WLR-01 v5.1 robot description (ROS 2)

URDF/xacro of WLR-01 v5.1:
- two-wheeled legged robot;
- serial legs: hip ST3215 → thigh 85 → knee ST3215 → shin 85 → GM5208 wheel;
- an iPhone 15 Pro as the head.

Everything here is generated from the Fusion v5.1 model, so dimensions, masses and inertias come from the real part geometry. Target: **ROS 2 Jazzy** (Ubuntu 24.04). The plain URDF also works in Isaac Sim / Isaac Lab without ROS.

## Contents
| Path | What |
|---|---|
| `urdf/wlr01.urdf.xacro` | Main description (generated). Args: `use_ros2_control` (true), `ros2_control_mode` (`mock` / `isaac`) |
| `urdf/wlr01.ros2_control.xacro` | ros2_control block (hand-written): legs = position, wheels = velocity |
| `urdf/wlr01_isaac.urdf` | Same robot as plain URDF, relative mesh paths, no ros2_control: for the Isaac Sim/Lab URDF importer |
| `meshes/visual/*.stl` | 20 visual meshes, already in metres and in each link's frame, split by material |
| `config/ros2_controllers.yaml` | joint_state_broadcaster + leg position + wheel velocity forward controllers, 100 Hz |
| `config/hardware_mapping.yaml` | URDF joint ↔ servo ID / zero count / direction / EEPROM limits, wheel driver pins |
| `config/model_report.md` | Mass, COM and inertia of every link, and every CAD body that went into it |
| `launch/display.launch.py` | RViz + joint sliders (starts in the nominal stance) |
| `launch/mock_control.launch.py` | ros2_control (mock or Isaac topics) + controllers + RViz |
| `rviz/wlr01.rviz` | RViz layout |
| `tools/check_model.py` | Self-check without ROS: tree, inertias, meshes, stance, mass/CoG, axis directions |

## Frames and conventions
- X forward (the phone screen faces +X), Y left, Z up; metres and radians (REP-103).
- **`base_link`** is the midpoint of the two hip axes, 0.157 m above the ground in the nominal stance.
- **q = 0: both legs straight down**. That is ST3215 count 2048 by assembly (DIMENSIONS.md section 2).
- Left and right joints use the same axes, so equal joint values give a mirror-symmetric pose.

| Joint | Type | Parent → child | Origin in parent (m) | Axis | Limits (rad) | Effort / velocity | Nominal |
|---|---|---|---|---|---|---|---|
| `left_hip_joint` / `right_hip_joint` | revolute | base_link → *_thigh_link | (0, ±0.0628, 0) | +Y: + swings the thigh backward | −0.7854 … 2.5307 (−45° … 145°) | 2.94 Nm / 4.71 rad/s | 0.8278 (47.43°) |
| `left_knee_joint` / `right_knee_joint` | revolute | *_thigh_link → *_shin_link | (0, ±0.0246, −0.085) | −Y: + folds the knee backward; q = 180° − interior angle | 0 … 2.4435 (0° … 140°) | 2.94 Nm / 4.71 rad/s | 1.6556 (94.86°) |
| `left_wheel_joint` / `right_wheel_joint` | continuous | *_shin_link → *_wheel_link | (0, ±0.0011, −0.085) | +Y: + rolls the robot forward | — | 0.15 Nm / 30 rad/s [I] | — |

**Nominal stance:** hip-to-axle 115 mm, wheel under the hip, tyre touching z = 0.
- Joint order everywhere (ros2_control, controllers, policy): left hip, left knee, right hip, right knee (servo IDs 1–4), then left wheel, right wheel.

**Sensor frames (fixed, on the phone):**

| Frame | Where | Axes |
|---|---|---|
| `phone_link` | Phone body centre | Same as base_link |
| `imu_link` | Phone centre (the real IMU position inside the phone is not published [I]) | Core Motion device frame: x = device right = +Z robot, y = device top = −Y robot, z = out of the screen = +X robot. Feed raw Core Motion vectors in this frame |
| `rear_camera_1/2/3_link` + `_optical_frame` | Lens centres from Apple's iPhone 15 Pro drawing ("REAR CAMERA 1/2/3") | link x looks −X (backward); optical frame z forward, x right, y down |
| `lidar_link` + `_optical_frame` | Apple drawing "REAR SENSOR" (LiDAR) | Looks −X |
| `front_camera_link` + `_optical_frame` | Front (TrueDepth) camera at the right-hand end of the Dynamic Island seen from the screen (Face ID parts are at the left end); ±2 mm [I] | Looks +X |

The phone sits landscape, screen forward, with the Dynamic Island toward the robot's right (−Y). That puts the rear cameras and the LiDAR facing **backward**.

## Mass model (from `config/model_report.md`)
| Link | Mass (kg) | Contents |
|---|---|---|
| base_link | 0.8004 | Tub, side plates, tray, cover/cradle, saddles, rear cap, 2 hip servos, iPhone, battery, all electronics, bearings, fasteners 30 g and wiring 45 g (point masses) |
| *_thigh_link | 0.0718 each | P05 thigh + P07 spigot + knee servo |
| *_shin_link | 0.1341 each | P06 shin + GM5208 stator + encoder board |
| *_wheel_link | 0.1721 each | GM5208 rotor + P08 rim + P09 tyre + P10 plug + magnet |
| **Total** | **1.5564** | CoG in the nominal stance: (−5.7, −0.1, 114.9) mm, 72.9 mm above the axle. Matches `cad/analysis/mass_cg.py` |

How the masses were set:
- **Printed parts:** CAD volume × effective density: body PETG 0.90, leg PETG 1.05, TPU 0.80 g/cm³ (walls + infill).
- **Vendor parts:** datasheet mass, spread uniformly over the CAD body.
- **Inertias:** exact mesh integrals, combined per link with the parallel-axis theorem.

## Collision geometry
Simple boxes and cylinders, written by the generator, so physics stays fast and stable:
- **body:** box, plus rear cap, cradle and phone;
- **thigh:** plate box + knee-servo box;
- **shin:** outer plate, motor foot, inner arm, U-bottom;
- **wheel:** **cylinder r 0.042 × 0.027** along Y. It is the only part meant to touch the ground.

## What is estimated [I] and should be measured
1. **GM5208 rotor/stator split** 95 / 109 g, modelled as a ring r 24–29.75 mm and a solid r 23 mm. This sets the wheel's spin inertia (Iyy 1.59e−4 kg m²). Measure by weighing a disassembled motor, or swing-test the wheel.
2. **Wheel effort 0.15 Nm and velocity 30 rad/s.** KV and resistance are unpublished. Measure KV with SimpleFOC `find_kv_rating`, then update `WHEEL_EFFORT/WHEEL_VEL` in the generator.
3. **Servo effort 2.94 Nm** is the 12 V stall. The servo's ~2 A current protection may cap it lower; measure on the bench. Velocity 4.71 rad/s = 45 rpm no-load.
4. **Joint damping/friction are 0 in the URDF on purpose.** The actuator models (DelayedPD for the servos, DC-motor model for the wheels, delays, friction, armature) belong in the Isaac Lab actuator config, identified on the bench.
5. **Servo directions and zero counts** in `config/hardware_mapping.yaml` must be measured per joint. Left and right are mirror-mounted.
6. Phone IMU position and front camera position (see the table above).

## Joint limits: where they come from
- **Hip and knee:** `cad/analysis/joint_limits.py` sweeps the v5 leg model in joint space for self-collision, ground excluded.
  - The knee is free from 0° (straight) to 140° (interior angle 40°; the wheel reaches the thigh ribs below that).
  - With the knee anywhere in 0°–140°, the hip is free from −48° to 148°. Beyond that the thigh and knee servo hit the phone cradle.
  - The URDF keeps a few degrees of margin: hip −45°…145°.
  - The sweep reports some single-angle "collisions" at multiples of 18°. These are polygon artifacts at the 1.0 mm design clearance between the knee-servo plug and the shin hub, not real contacts.
- **In normal use (wheel under the hip, h 58–168 mm):** hip 9°…70°, knee 18°…140°.

## Build and test (on beast24, not the laptop)
```bash
# from the laptop: copy the package (or the whole ros2_ws) to the server
rsync -a ~/Documents/Projects/robots/wlr01_robot/ros2_ws/ beast24:~/wlr01_ws/

# on beast24
source /opt/ros/jazzy/setup.bash
sudo apt install ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui ros-jazzy-ros2-control \
                 ros-jazzy-ros2-controllers liburdfdom-tools        # once
cd ~/wlr01_ws && colcon build --packages-select wlr01_description && source install/setup.bash

xacro src/wlr01_description/urdf/wlr01.urdf.xacro > /tmp/wlr01.urdf
check_urdf /tmp/wlr01.urdf                                   # tree printout, no errors
ros2 run wlr01_description check_model.py /tmp/wlr01.urdf    # must print RESULT: PASS

ros2 launch wlr01_description display.launch.py              # RViz + sliders (needs a display / X forwarding)
ros2 launch wlr01_description mock_control.launch.py         # ros2_control mock + controllers
ros2 control list_controllers                                # 3 controllers active
ros2 topic pub --once /leg_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.6, 1.2, 0.6, 1.2]}"
```
If ROS on beast24 lives in a pixi environment, run the same commands inside it (`pixi shell`).

## Isaac Sim / Isaac Lab
Import `urdf/wlr01_isaac.urdf` (mesh paths are relative, so keep the folder layout).
- Floating base: `fix_base = False`. Merge fixed joints = True: the sensor frames fold into base_link, so recreate any camera/IMU you need from the poses above.
- Joint drives:
  - legs: position (stiffness/damping from bench identification, through `DelayedPDActuatorCfg`);
  - wheels: velocity or effort (`DCMotorCfg`).
- Self-collision: off between adjacent links (default).
- Spawn height for the nominal stance: base_link at z = 0.157 m, with the joints at the nominal values above.
- Policy rate 100 Hz (physics 500 Hz, decimation 5), joint order as above.

With `ros2_control_mode:=isaac`, ros2_control talks to Isaac Sim through `/isaac_joint_commands` and `/isaac_joint_states` (needs `topic_based_ros2_control`).

## Real robot
The robot runs without ROS: the iPhone app talks UDP over USB to the single ESP32-S3 (`protocol/PROTOCOL.md`, `docs/WIRING.md`). There is **no ros2_control hardware plugin for the real robot yet**. Use `config/hardware_mapping.yaml` for the joint ↔ servo conversion (651.9 counts/rad around count 2048).

## Regenerating after a CAD change
1. In Fusion, rebuild with `cad/build/build_v5.py`, then run `cad/build/export_urdf_parts_v5.py`. It writes per-body STLs and `manifest.json` to `cad/stl/urdf_parts/`.
2. On any machine: `python3 cad/build/make_urdf_v5.py`. This rewrites the meshes, both URDFs and `config/model_report.md`.
3. Check: `python3 ros2_ws/src/wlr01_description/tools/check_model.py`.

Never edit the generated URDFs by hand. Change the CAD, or the constants at the top of `make_urdf_v5.py` (masses, limits, efforts), and regenerate.
