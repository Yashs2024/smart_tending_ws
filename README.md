# Smart Robotic Machine-Tending Cell (ROS 2 Jazzy + Gazebo Harmonic)

![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-22314E?logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-FF6F00?logo=gazebo&logoColor=white)
![OpenCV](https://img.shields.io/badge/Vision-OpenCV-5C3EE8?logo=opencv&logoColor=white)
![Python](https://img.shields.io/badge/Language-Python_3-3776AB?logo=python&logoColor=white)

An autonomous 5-DOF robotic machine-tending workcell simulation built with **ROS 2 Jazzy**, **Gazebo Harmonic**, and **OpenCV**. Set inside an industrial factory shop floor, the cell performs closed-loop vision-guided picking from a raised-pedestal input tray, loads parts directly into an interlocked 3-sided CNC machine enclosure with a live 5-second analog timer clock, unloads them onto a high-contrast conveyor, inspects hole counts via overhead vision, and runs pipelined parallel picking while sorting parts into Accept/Reject bins and logging cycle metrics to CSV.

---

## Demo Video & Screenshots

> **Media Setup:** Upload your screenshots and recording into `docs/media/` (or drag and drop them directly into GitHub's web editor), then replace the placeholder lines below with the image tags.

### Full Cycle Demo Video
*Placeholder — drag and drop your `.mp4` demo video here in GitHub's editor, or link a YouTube/Drive recording.*

<!-- Uncomment after uploading docs/media/demo_thumbnail.png:
[![Smart Tending Cell Demo](docs/media/demo_thumbnail.png)](https://github.com/Yashs2024/smart_tending_ws)
-->

### Workcell & Vision Gallery

| Factory Workcell & CNC Enclosure | Dual-Camera OpenCV HUD |
| :---: | :---: |
| *Upload `docs/media/workcell_overview.png`* | *Upload `docs/media/dual_camera_hud.png`* |
| *5-DOF arm with mounted servos, 3-sided CNC machine, camera gantry & factory floor* | *CAM 1: Input tray localization \| CAM 2: Hole-count PASS/FAIL* |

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
        CNC["3-Sided CNC Machine + 5s Timer Clock<br/>(/fixture_timer/cmd_pos)"]
        CAM1["Camera 1: Input Tray<br/>(/input_camera/image_raw)"]
        CAM2["Camera 2: Inspection<br/>(/inspection_camera/image_raw)"]
        PUSHER["Grounded Pneumatic Reject Pusher<br/>(/reject_pusher/cmd_pos)"]
    end

    BRIDGE["ros_gz_bridge"]

    subgraph ROS2["ROS 2 Jazzy Nodes"]
        VIS["tending_vision<br/>(dual_vision_node)"]
        SUP["tending_supervisor<br/>(supervisor_node FSM + BG Sort Worker)"]
        CSV[("cycle_log.csv")]
    end

    CAM1 --> BRIDGE
    CAM2 --> BRIDGE
    BRIDGE --> VIS

    VIS -->|"/tending/input_part_pose<br/>/tending/input_part_count"| SUP
    VIS -->|"/tending/inspection_result<br/>(PASS / FAIL / NONE)"| SUP

    SUP -->|"FollowJointTrajectory<br/>(/arm_group_controller)"| ARM
    SUP -->|"/gripper/cmd_pos<br/>/reject_pusher/cmd_pos<br/>/fixture_timer/cmd_pos"| BRIDGE
    SUP -->|"/tending/attach and detach"| BRIDGE
    BRIDGE --> ARM
    BRIDGE --> CNC
    BRIDGE --> PUSHER
    BRIDGE --> DJ
    SUP --> CSV
```

---

## Workcell & Hardware Specifications

| Subsystem | Specification | Key Design Feature |
| :--- | :--- | :--- |
| **Manipulator** | Blue 5-DOF Articulated Arm + Mounted Servos | Analytical vertical-plunge IK (`j2 + j3 + j5 ≈ π`), face-aligned `MG996R` (J1–J3) & `Micro` (J4–J5) motors on preserved visual links, auto-activated `arm_group_controller` |
| **End-Effector** | Linear Parallel-Jaw Gripper | Prismatic sliding jaws (`0.000–0.022 m`), notched soft-rubber pads, `p_gain=800` + `DetachableJoint` assist |
| **Workpieces** | `36 × 36 × 22 mm` (`60 g`) Machined Blocks | `good_part` (1 center hole = `PASS`), `defect_part` (2 holes = `FAIL`) |
| **Input Tray** | Green Tray with 3 Raised Pedestals | `26 × 26 × 10 mm` pedestals along `r = 0.195 m` arc so jaws drop into free air |
| **CNC Machine Fixture** | 3-Sided Enclosure + `150 × 150 mm` Bed | Open `+X` loading side & clear vertical plunge zone, side viewing windows, recessed spindle, 3-color status beacon, and live 5-second analog timer clock |
| **Conveyor Belt** | Matte Industrial Navy Blue (`Z = 0.045 m`) | High brightness contrast for OpenCV segmentation; starts **1.0 s** after part release while arm retracts asynchronously |
| **Reject Pusher** | Grounded Pneumatic Linear Cylinder | Bolted flush to table on dual stanchions with realistic contact/inertial physics and `0.160 m` chrome rod stroke |
| **Overhead Cameras** | Dual 640×480 RGB Cameras on Gantry | Supported by grounded 4-post aluminum gantry with vertical drop rods & mounting flanges (`cast_shadows=false`) |
| **Factory Environment** | Industrial Shop-Floor Backdrop | Yellow floor safety perimeter, 4 corner bollards, standing PLC control cabinet, pallets/crates, storage rack, and two-tone bay walls |

---

## Supervisory Finite-State Machine (FSM)

The `supervisor_node` runs a closed-loop state machine featuring direct Tray → CNC Fixture transport (no home detour), Camera 1 pick verification, safety interlock services, live 5-second CNC clock actuation, 1-second conveyor start, and **pipelined parallel picking** once a part reaches the reject zone (`Y = -0.32`).

```mermaid
stateDiagram-v2
    [*] --> INITIALIZE : Auto-activate controller, detach joints and home arm
    INITIALIZE --> DETECT_INPUT : Wait for Camera 1 pose

    DETECT_INPUT --> PICK_PART : Nearest part localized
    PICK_PART --> VERIFY_PICK_CAM1 : Vertical plunge, clamp, attach and swing directly to CNC hover

    VERIFY_PICK_CAM1 --> PICK_PART : Count unchanged - retry and re-localize
    VERIFY_PICK_CAM1 --> LOAD_FIXTURE : Count dropped - pick verified

    LOAD_FIXTURE --> VERIFY_INTERLOCKS : Place in CNC fixture and hover clear
    VERIFY_INTERLOCKS --> FAULT_INHIBIT : Fault injected via inject_fault
    FAULT_INHIBIT --> VERIFY_INTERLOCKS : Operator reset via reset_fault

    VERIFY_INTERLOCKS --> PROCESS_TIMED_5S : Interlocks OK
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

## Repository Structure

```text
smart_tending_ws/
├── docs/
│   └── media/                           # Place screenshots & demo video here
├── src/
│   ├── tending_bringup/
│   │   └── launch/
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
│   │       └── tending_world.sdf        # CNC enclosure, 5s clock, grounded pusher, gantry & factory floor
│   ├── tending_supervisor/
│   │   └── tending_supervisor/
│   │       └── supervisor_node.py       # Pipelined FSM, vertical-plunge IK, 1s belt start & CSV log
│   └── tending_vision/
│       └── tending_vision/
│           └── dual_vision_node.py      # OpenCV dual-camera localization & inspection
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

Open **3 separate terminals** (source `~/smart_tending_ws/install/setup.bash` in each):

1. **Terminal 1 — Launch Gazebo Workcell & Bridges:**
   ```bash
   source ~/smart_tending_ws/install/setup.bash
   ros2 launch tending_bringup workcell_sim.launch.py
   ```
2. **Terminal 2 — Start Dual-Camera Vision Node:**
   ```bash
   source ~/smart_tending_ws/install/setup.bash
   ros2 run tending_vision dual_vision_node
   ```
3. **Terminal 3 — Start Machine-Tending Supervisor:**
   ```bash
   source ~/smart_tending_ws/install/setup.bash
   ros2 run tending_supervisor supervisor_node
   ```

### Testing Safety Interlocks (Optional)

While the cell is running, you can inject a CNC fixture interlock fault and clear it via ROS 2 services:

```bash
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

## Future Roadmap

- [ ] Add hole-centering concentricity & outer dimensional tolerance checks to Camera 2.
- [ ] Integrate MoveIt 2 for collision-aware trajectory planning around dynamic obstacles.
- [ ] Add a ROS 2 / Web dashboard for real-time OEE, yield rate, and fault monitoring.
- [ ] Deploy kinematics & vision pipeline to physical 5-DOF hardware (ESP32/Arduino servo bridge).