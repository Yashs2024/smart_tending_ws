# Smart Robotic Machine-Tending Cell (ROS 2 Jazzy + Gazebo Harmonic)

[![ROS 2 Jazzy CI](https://github.com/Yashs2024/smart_tending_ws/actions/workflows/ros2_ci.yml/badge.svg)](https://github.com/Yashs2024/smart_tending_ws/actions/workflows/ros2_ci.yml)
![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-22314E?logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-FF6F00?logo=gazebo&logoColor=white)
![OpenCV](https://img.shields.io/badge/Vision-OpenCV-5C3EE8?logo=opencv&logoColor=white)
![Python](https://img.shields.io/badge/Language-Python_3-3776AB?logo=python&logoColor=white)

An autonomous 5-DOF robotic machine-tending workcell simulation built with **ROS 2 Jazzy**, **Gazebo Harmonic**, and **OpenCV** for Final Year B.E. (Automation & Robotics Engineering) at **MES Wadia College of Engineering, Pune (SPPU)**. Set inside an industrial shop-floor environment, the cell performs closed-loop vision-guided picking from a raised-pedestal input tray, loads parts directly into an interlocked 3-sided CNC machine enclosure with a live 5-second timer clock and 3-color status stack light, unloads them onto a high-contrast conveyor, inspects hole counts via overhead vision, and runs pipelined parallel picking while displaying live OEE telemetry and logging cycle metrics to CSV.

---

## Problem Statement & Objectives

### Problem Statement
Manual machine tending and post-process quality screening expose operators to repetitive strain, CNC loading hazards, and inconsistent visual inspection. This project develops a low-cost tabletop robotic machine-tending cell—within a **₹30,000–₹35,000** prototype budget (**₹31,400** planned BOM)—capable of locating lightweight workpieces, loading and unloading a simulated interlocked machining fixture, inspecting visible geometric features, and automatically segregating accepted and rejected components.

### Measurable Objectives

| # | Objective | Engineering Target |
| :---: | :--- | :--- |
| **1** | **Modular 5-DOF Manipulator** | 5 positioning joints, **100 g** target payload, verified reach to all workcell stations. |
| **2** | **Planar Vision Localization** | Reliable overhead workpiece detection on the input tray with recorded localization error. |
| **3** | **Interlocked CNC Tending** | Direct load/unload cycle with explicit process inhibition under injected interlock faults and deliberate operator reset. |
| **4** | **Automated QC & Segregation** | Feature-based hole-count classification (`PASS`/`FAIL`), automated Accept/Reject sorting, and per-cycle CSV traceability. |
| **5** | **Virtual Workcell & Digital Twin** | Full Gazebo Harmonic + ROS 2 Jazzy simulation with live OEE telemetry and pipelined throughput optimization prior to Stage-II fabrication. |

---

## Demo Video & Screenshots

> **Media Setup:** Upload your screenshots and recording into `docs/media/` (or drag and drop them directly into GitHub's web editor), then uncomment the image tags below.

### Full Cycle Demo Video
*Placeholder — drag and drop your `.mp4` / `.gif` demo recording here in GitHub's editor, or link a YouTube/Drive recording.*

<!-- Uncomment after uploading docs/media/demo_thumbnail.png:
[![Smart Tending Cell Demo](docs/media/demo_thumbnail.png)](https://github.com/Yashs2024/smart_tending_ws)
-->

### Workcell & Vision Gallery

| Factory Workcell & CNC Enclosure | Dual-Camera OpenCV & Live OEE HUD |
| :---: | :---: |
| *Upload `docs/media/workcell_overview.png`* | *Upload `docs/media/dual_camera_hud.png`* |
| *5-DOF arm with face-aligned servos, 3-sided CNC machine, live stack light & factory floor* | *CAM 1: Input tray localization \| CAM 2: Hole-count PASS/FAIL \| Live OEE Bar* |

| Vertical-Plunge Parallel Grasp | Grounded Reject Pusher & Sorting |
| :---: | :---: |
| *Upload `docs/media/vertical_grasp.png`* | *Upload `docs/media/sorting_bins.png`* |
| *Linear parallel-jaw gripper with notched rubber pads* | *1-hole PASS drops to Green Bin \| 2-hole FAIL pushed to Red Bin* |

<!-- Once the screenshots are uploaded to docs/media/, replace the placeholder text cells above with:
![Workcell Overview](docs/media/workcell_overview.png)
![Dual Camera Vision](docs/media/dual_camera_hud.png)
![Parallel Grasp](docs/media/vertical_grasp.png)
![Sorting Actuation](docs/media/sorting_bins.png)
-->

---

## System Architecture

```mermaid
flowchart TB
    subgraph GZ["Gazebo Harmonic Simulation (smart_tending_world)"]
        ARM["5-DOF Arm + Face-Aligned Servos + Parallel Gripper<br/>(gz_ros2_control + JointPositionController)"]
        DJ["DetachableJoint Assist<br/>(Bound to wrist link)"]
        CNC["3-Sided CNC Machine + 5s Clock + Live Stack Light<br/>(/fixture_timer/cmd_pos and /cnc_beacon/*)"]
        CAM1["Camera 1: Input Tray<br/>(/input_camera/image_raw)"]
        CAM2["Camera 2: Inspection<br/>(/inspection_camera/image_raw)"]
        PUSHER["Grounded Pneumatic Reject Pusher<br/>(/reject_pusher/cmd_pos)"]
    end

    BRIDGE["ros_gz_bridge"]

    subgraph ROS2["ROS 2 Jazzy Nodes"]
        VIS["tending_vision<br/>(dual_vision_node + OEE HUD)"]
        SUP["tending_supervisor<br/>(supervisor_node FSM + BG Sort Worker)"]
        CSV[("cycle_log.csv")]
    end

    CAM1 --> BRIDGE
    CAM2 --> BRIDGE
    BRIDGE --> VIS

    VIS -->|"/tending/input_part_pose<br/>/tending/input_part_count"| SUP
    VIS -->|"/tending/inspection_result<br/>(PASS / FAIL / NONE)"| SUP
    SUP -->|"/tending/telemetry<br/>(JSON OEE and Beacon State)"| VIS

    SUP -->|"FollowJointTrajectory<br/>(/arm_group_controller)"| ARM
    SUP -->|"/gripper/cmd_pos<br/>/reject_pusher/cmd_pos<br/>/fixture_timer/cmd_pos<br/>/cnc_beacon/*"| BRIDGE
    SUP -->|"/tending/attach and detach"| BRIDGE
    BRIDGE --> ARM
    BRIDGE --> CNC
    BRIDGE --> PUSHER
    BRIDGE --> DJ
    SUP --> CSV
```

---

## Kinematics, Torque & Control Summary

### Analytical Vertical-Plunge Inverse Kinematics
To pick and place planar blocks without colliding with tray walls or the CNC fixture lip, the 5-DOF manipulator enforces a **downward vertical-plunge wrist constraint**:

$$j_2 + j_3 + j_5 \approx \pi \quad (\text{hover: } 3.05\text{ rad},\; \text{grasp: } 3.10\text{ rad})$$

Given a target TCP position $(x, y, z)$, base yaw $\theta_1$ compensates for the lateral wrist offset ($19.3\text{ mm}$), and the planar 2-link wrist target $(r_w, z_w)$ is solved analytically via the law of cosines:

$$\cos(j_3) = \frac{r_w^2 + z_w^2 - L_1^2 - L_2^2}{2 L_1 L_2}, \qquad j_2 = \operatorname{atan2}(r_w, z_w) - \operatorname{atan2}\!\left(L_2 \sin j_3,\; L_1 + L_2 \cos j_3\right)$$

### Kinematic Parameters & Stage-I Mechanical Sizing

| Parameter | Implemented Gazebo URDF | Stage-I Analytical Sizing (Ch. 5) |
| :--- | :---: | :---: |
| **Shoulder Height ($z_{\text{shoulder}}$)** | `96.16 mm` | `120.0 mm` (provisional) |
| **Upper Arm Length ($L_1$)** | `114.23 mm` | `140.0 mm` (provisional) |
| **Forearm Length ($L_2$)** | `129.82 mm` | `130.0 mm` (provisional) |
| **Wrist-to-TCP Offset ($L_{\text{grip}}$)** | `70.00 mm` | `70.0 mm` |
| **Workspace / Station Reach** | `r = 80–235 mm` (vertical plunge) | `340 mm` max aligned horizontal reach |
| **Target Payload / Simulated Block** | `60 g` (`36 × 36 × 22 mm`) | `100 g` design payload |
| **Worst-Case Shoulder Torque** | — | `1.238 N·m` static / `3.095 N·m` sizing (`2.5×`) |
| **Worst-Case Elbow Torque** | — | `0.532 N·m` static / `1.329 N·m` sizing (`2.5×`) |
| **Min. Jaw Normal Force ($\mu = 0.30, S = 2$)** | Prismatic `0–22 mm`, `p_gain = 800` | `≥ 3.27 N` per jaw |

---

## Workcell & Hardware Specifications

| Subsystem | Specification | Key Design Feature |
| :--- | :--- | :--- |
| **Manipulator** | Blue 5-DOF Articulated Arm + Mounted Servos | Analytical vertical-plunge IK, face-aligned `MG996R` (J1–J3) & `Micro` (J4–J5) motors on preserved visual links, auto-activated `arm_group_controller` |
| **End-Effector** | Linear Parallel-Jaw Gripper | Prismatic sliding jaws (`0.000–0.022 m`), notched soft-rubber pads, `p_gain=800` + `DetachableJoint` assist |
| **Workpieces** | `36 × 36 × 22 mm` (`60 g`) Machined Blocks | `good_part` (1 center hole = `PASS`), `defect_part` (2 holes = `FAIL`) |
| **Input Tray** | Green Tray with 3 Raised Pedestals | `26 × 26 × 10 mm` pedestals along `r = 0.195 m` arc so jaws drop into free air |
| **CNC Machine Fixture** | 3-Sided Enclosure + `150 × 150 mm` Bed | Open `+X` loading side & clear vertical plunge zone, side viewing windows, recessed spindle, live 5-second analog timer clock & **live 3-color stack light** (`Green` / `Amber` / `Red`) |
| **Conveyor Belt** | Matte Industrial Navy Blue (`Z = 0.045 m`) | High brightness contrast for OpenCV segmentation; starts **1.0 s** after part release while arm retracts asynchronously |
| **Reject Pusher** | Grounded Pneumatic Linear Cylinder | Bolted flush to table on dual stanchions with realistic contact/inertial physics and `0.160 m` chrome rod stroke |
| **Overhead Cameras** | Dual 640×480 RGB Cameras on Gantry | Supported by grounded 4-post aluminum gantry with vertical drop rods & mounting flanges (`cast_shadows=false`) |
| **Factory Environment** | Industrial Shop-Floor Backdrop | Yellow floor safety perimeter, 4 corner bollards, standing PLC control cabinet, pallets/crates, storage rack & bay walls |

---

## Supervisory Finite-State Machine (FSM)

The `supervisor_node` executes a closed-loop FSM with direct Tray → CNC Fixture transport, Camera 1 pick verification, interlock fault handling, live CNC stack-light control, 1-second conveyor start, and **pipelined parallel picking** once a part reaches the reject zone (`Y = -0.32`).

```mermaid
stateDiagram-v2
    [*] --> INITIALIZE : Auto-activate controller, detach joints and home arm
    INITIALIZE --> DETECT_INPUT : Wait for Camera 1 pose

    DETECT_INPUT --> PICK_PART : Nearest part localized
    PICK_PART --> VERIFY_PICK_CAM1 : Vertical plunge, clamp, attach and swing directly to CNC hover

    VERIFY_PICK_CAM1 --> PICK_PART : Count unchanged - retry and re-localize
    VERIFY_PICK_CAM1 --> LOAD_FIXTURE : Count dropped - pick verified

    LOAD_FIXTURE --> VERIFY_INTERLOCKS : Place in CNC fixture and hover clear
    VERIFY_INTERLOCKS --> FAULT_INHIBIT : Fault injected via inject_fault (Red Beacon)
    FAULT_INHIBIT --> VERIFY_INTERLOCKS : Operator reset via reset_fault (Green Beacon)

    VERIFY_INTERLOCKS --> PROCESS_TIMED_5S : Interlocks OK (Amber Beacon)
    PROCESS_TIMED_5S --> UNLOAD_TO_CONVEYOR : 5s live CNC clock sweep complete

    UNLOAD_TO_CONVEYOR --> CONVEY_TO_INSPECTION : Release on belt, async retract and start belt in 1.0s
    CONVEY_TO_INSPECTION --> INSPECT_PART : Advance to Camera 2 at Y = -0.16

    INSPECT_PART --> CONVEY_TO_REJECT_ZONE : PASS or FAIL decision logged
    CONVEY_TO_REJECT_ZONE --> BG_SORT_AND_LOG : Spawn background sort at Y = -0.32
    CONVEY_TO_REJECT_ZONE --> DETECT_INPUT : Immediately start picking next part

    BG_SORT_AND_LOG --> ALL_PARTS_COMPLETED : Final part sorted and logged to CSV
    ALL_PARTS_COMPLETED --> [*]
```

---

## Dual-Camera Vision & Inspection Logic

```mermaid
flowchart LR
    subgraph CAM1["Camera 1: Input Tray Localization"]
        C1_IMG["RGB Frame (640x480)"] --> C1_HSV["Green Tray Mask +<br/>Inner Padding"]
        C1_HSV --> C1_FLT["Contour Area and<br/>Aspect Ratio Filter"]
        C1_FLT --> C1_OUT["Publish (X, Y, Z) Pose<br/>and Live Part Count"]
    end

    subgraph CAM2["Camera 2: Conveyor Hole Inspection"]
        C2_IMG["Grayscale ROI<br/>(Conveyor Window)"] --> C2_MED["Adaptive Threshold<br/>(belt_median + 22)"]
        C2_MED --> C2_ERO["Erode Part Mask<br/>(Remove Outer Edges)"]
        C2_ERO --> C2_HOLE["Count Dark Holes<br/>(0-70 Intensity)"]
        C2_HOLE --> C2_DEC{"hole_count == 1?"}
        C2_DEC -->|"Yes"| PASS["Publish: PASS<br/>(Large Green Accept Bin)"]
        C2_DEC -->|"No / None"| FAIL["Publish: FAIL<br/>(Red Reject Bin)"]
    end
```

---

## ROS 2 Interface Reference

| Interface | Type | Kind | Producer → Consumer | Purpose |
| :--- | :--- | :---: | :--- | :--- |
| `/input_camera/image_raw` | `sensor_msgs/msg/Image` | Topic | Gazebo Bridge → `dual_vision_node` | Overhead Camera 1 RGB stream (640×480) |
| `/inspection_camera/image_raw` | `sensor_msgs/msg/Image` | Topic | Gazebo Bridge → `dual_vision_node` | Overhead Camera 2 RGB stream (640×480) |
| `/tending/input_part_pose` | `geometry_msgs/msg/PoseStamped` | Topic | `dual_vision_node` → `supervisor_node` | Localized world `(X, Y, Z)` pose of nearest tray block |
| `/tending/input_part_count` | `std_msgs/msg/Int32` | Topic | `dual_vision_node` → `supervisor_node` | Live part count on tray for closed-loop pick verification |
| `/tending/inspection_result` | `std_msgs/msg/String` | Topic | `dual_vision_node` → `supervisor_node` | Hole-count classification (`PASS` / `FAIL` / `NONE`) |
| `/tending/state` | `std_msgs/msg/String` | Topic | `supervisor_node` → Monitor | Current FSM state string |
| `/tending/telemetry` | `std_msgs/msg/String` | Topic | `supervisor_node` → `dual_vision_node` | JSON OEE payload (state, beacon, yield %, avg cycle, interlock) |
| `/gripper/cmd_pos` | `std_msgs/msg/Float64` | Topic | `supervisor_node` → Gazebo Bridge | Parallel-jaw gripper aperture command (`0.0022–0.022 m`) |
| `/reject_pusher/cmd_pos` | `std_msgs/msg/Float64` | Topic | `supervisor_node` → Gazebo Bridge | Grounded pneumatic pusher stroke (`0.000–0.160 m`) |
| `/fixture_timer/cmd_pos` | `std_msgs/msg/Float64` | Topic | `supervisor_node` → Gazebo Bridge | Live 5-second CNC analog timer clock needle angle (`0–2π rad`) |
| `/cnc_beacon/{green,amber,red}` | `std_msgs/msg/Float64` | Topic | `supervisor_node` → Gazebo Bridge | Live 3-tier CNC status stack light actuation |
| `/tending/{attach,detach}/<part>` | `std_msgs/msg/Empty` | Topic | `supervisor_node` → Gazebo Bridge | `DetachableJoint` grasp assist per workpiece |
| `/arm_group_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Action | `supervisor_node` → `gz_ros2_control` | 5-DOF joint trajectory execution (`joint_1`–`joint_5`) |
| `/tending/inject_fault` | `std_srvs/srv/SetBool` | Service | Operator → `supervisor_node` | Injects CNC interlock fault (triggers `FAULT_INHIBIT` + Red beacon) |
| `/tending/reset_fault` | `std_srvs/srv/Trigger` | Service | Operator → `supervisor_node` | Deliberate operator reset to resume cell safely |

---

## Quantitative Results & Performance

> *Transparent Reporting Note (Report Section 7.3):* Stage-I analytical estimates and Gazebo Harmonic simulation outcomes are reported separately from Stage-II physical hardware trials (scheduled January–April 2027).

| Category | Metric | Observed / Calculated Value | Status & Basis |
| :--- | :--- | :--- | :--- |
| **Throughput (Gazebo)** | Sequential 3-Part Flow (with home detour) | `112.9–118.3 s` / cycle *(WSL ~20% RTF)* | Verified in Gazebo Harmonic logs |
| **Throughput (Gazebo)** | Direct CNC + Pipelined Parallel Picking | Eliminates home detour + overlaps final sort with next pick | Active in `supervisor_node.py` (logged to `cycle_log.csv`) |
| **Pick Verification** | Camera 1 Closed-Loop Retry | 3/3 parts verified (`3→2→1→0`) on nominal runs | Verified in Gazebo Harmonic |
| **Vision Inspection** | Camera 2 Hole-Count Classification | `PASS` (1 hole) vs `FAIL` (2 holes) accurately segregated (`2 PASS, 1 FAIL`) | Verified in Gazebo Harmonic |
| **Interlock Safety** | Fault Inhibit & Deliberate Reset | Machining inhibited on `/tending/inject_fault` (Red beacon) until `/tending/reset_fault` | Verified in Gazebo Harmonic |
| **Stage-I Sizing** | Shoulder / Elbow Sizing Torque (`2.5×`) | `3.095 N·m` / `1.329 N·m`; Grip force `≥ 3.27 N/jaw` | Analytical (Chapter 5, 100 g target payload) |
| **Stage-II Hardware** | Physical Accuracy, Repeatability & 10+ Trial Confusion Matrix | Planned for Jan–Apr 2027 physical prototype (ESP32 + printed 5-DOF arm) | Scheduled (Chapter 6 & 8) |

---

## Repository Structure

```text
smart_tending_ws/
├── .github/
│   └── workflows/
│       └── ros2_ci.yml                  # Automated ROS 2 Jazzy CI (Python, SDF, Xacro, check_urdf, meshes)
├── docs/
│   └── media/                           # Screenshots & demo video
├── src/
│   ├── tending_bringup/
│   │   └── launch/
│   │       ├── full_cell_demo.launch.py # One-command full cell launch (Gazebo + Vision HUD + Supervisor)
│   │       └── workcell_sim.launch.py   # Gazebo Harmonic, spawns, 60s controller timeout & ros_gz_bridge
│   ├── tending_description/
│   │   ├── config/ros2_controllers.yaml # Arm JointTrajectoryController config
│   │   ├── meshes/
│   │   │   ├── ar4_gripper/             # Parallel gripper STL meshes
│   │   │   ├── assembled/               # Assembled arm link STLs
│   │   │   └── motors/                  # Face-aligned MG996R & Micro servo STLs
│   │   ├── urdf/
│   │   │   ├── tending_arm.urdf.xacro   # 5-DOF arm, mounted servos, parallel gripper & DetachableJoint
│   │   │   ├── good_part.sdf            # 1-hole machined block (36x36x22mm)
│   │   │   ├── defect_part.sdf          # 2-hole machined block (36x36x22mm)
│   │   │   ├── input_camera.sdf         # Overhead Camera 1
│   │   │   └── inspection_camera.sdf    # Conveyor Camera 2
│   │   └── worlds/
│   │       └── tending_world.sdf        # CNC enclosure, 5s clock, live beacon, grounded pusher, gantry & factory
│   ├── tending_supervisor/
│   │   └── tending_supervisor/
│   │       └── supervisor_node.py       # Pipelined FSM, vertical-plunge IK, live beacon, OEE telemetry & CSV log
│   └── tending_vision/
│       └── tending_vision/
│           └── dual_vision_node.py      # OpenCV dual-camera localization, inspection & live OEE HUD
├── .gitignore
└── README.md
```

---

## Setup & Installation

### Prerequisites

* **OS:** Ubuntu 24.04 LTS (Native or WSL 2)
* **ROS 2:** Jazzy Jalisco (`ros-jazzy-desktop`)
* **Simulator:** Gazebo Harmonic (`ros-jazzy-ros-gz`, `ros-jazzy-gz-ros2-control`)
* **Python Dependencies:** `opencv-python`, `numpy`, `cv_bridge`

### Clone & Build

```bash
git clone [https://github.com/Yashs2024/smart_tending_ws.git](https://github.com/Yashs2024/smart_tending_ws.git) ~/smart_tending_ws
cd ~/smart_tending_ws
colcon build --symlink-install
source install/setup.bash
```

---

## Running the Simulation

### Option 1: One-Command Full Cell Launch (Recommended)

Launches Gazebo Harmonic (`t = 0s`), the Dual-Camera Vision & Live OEE HUD (`t = 8s`), and the Machine-Tending Supervisor (`t = 14s`) from a single terminal:

```bash
source ~/smart_tending_ws/install/setup.bash
ros2 launch tending_bringup full_cell_demo.launch.py
```

### Option 2: Modular 3-Terminal Launch (For Debugging)

1. **Terminal 1 — Launch Gazebo Workcell & Bridges:**
   ```bash
   source ~/smart_tending_ws/install/setup.bash
   ros2 launch tending_bringup workcell_sim.launch.py
   ```
2. **Terminal 2 — Start Dual-Camera Vision & OEE HUD:**
   ```bash
   source ~/smart_tending_ws/install/setup.bash
   ros2 run tending_vision dual_vision_node
   ```
3. **Terminal 3 — Start Machine-Tending Supervisor:**
   ```bash
   source ~/smart_tending_ws/install/setup.bash
   ros2 run tending_supervisor supervisor_node
   ```

### Testing Safety Interlocks & Live Red Stack Light

While the cell is running, open a new terminal to inject a CNC interlock fault (turns the CNC stack light **Red** and displays **`FAULT INHIBIT`** on the OEE HUD) and clear it with a deliberate operator reset:

```bash
source ~/smart_tending_ws/install/setup.bash

# Trigger safety inhibit before machining starts
ros2 service call /tending/inject_fault std_srvs/srv/SetBool "{data: true}"

# Perform deliberate operator reset to resume
ros2 service call /tending/reset_fault std_srvs/srv/Trigger "{}"
```

---

## Cycle Telemetry (`cycle_log.csv`)

Every completed part appends a structured record to `~/smart_tending_ws/cycle_log.csv` (thread-safe with background sorting):

| `cycle_id` | `timestamp` | `part_name` | `det_x` | `det_y` | `interlock_ok` | `inspection` | `destination` | `cycle_time_s` |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `1` | `2026-12-18 16:45:12` | `part_good_1` | `-0.043` | `0.190` | `True` | `PASS` | `ACCEPT_BIN` | `26.80` |

---

## Stage-II Roadmap (January – April 2027)

- [ ] **Jan 2027:** Finalize SolidWorks mechanical design, actuator selection, safety review & component procurement (₹31,400 BOM).
- [ ] **Feb 2027:** 3D-print (PETG) & assemble 5-DOF arm, parallel gripper, and sensor-equipped fixture; bench-test joints & ESP32 I/O.
- [ ] **Mar 2027:** Planar camera calibration (Zhang's method + homography), MoveIt 2 collision integration & end-to-end physical cell integration.
- [ ] **Apr 2027:** Conduct repeated physical trials (localization error, confusion matrix, interlock fault injection & cycle-time analysis).

---

## Team & Academic Credits

**Final Year B.E. Project (Course 402047) — Academic Year 2026–27**  
Department of Automation & Robotics Engineering, Modern Education Society's Wadia College of Engineering, Pune (Savitribai Phule Pune University).

| Team Member | University PRN | Primary Focus |
| :--- | :---: | :--- |
| **Atharv Joshi** | `72312981K` | Mechanical Design, CAD & Fabrication |
| **Samruddhi Tambe** | `72313235G` | Fixture Interlocks, Sensors & Documentation |
| **Yash Surve** | `72313225K` | ROS 2 Architecture, Gazebo Simulation, Vision & FSM |
| **Parth Sail** | `72313159H` | Computer Vision Pipeline & System Integration |

* **Project Guide:** Prof. Priyanka Suryawanshi (Assistant Professor, Dept. of Automation & Robotics Engineering)
* **Head of Department:** Dr. V. N. Chougule