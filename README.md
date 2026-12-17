# Smart Robotic Machine-Tending Cell (ROS 2 Jazzy + Gazebo Harmonic)

![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-22314E?logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-FF6F00?logo=gazebo&logoColor=white)
![OpenCV](https://img.shields.io/badge/Vision-OpenCV-5C3EE8?logo=opencv&logoColor=white)
![Python](https://img.shields.io/badge/Language-Python_3-3776AB?logo=python&logoColor=white)

An autonomous 5-DOF robotic machine-tending workcell simulation built with **ROS 2 Jazzy**, **Gazebo Harmonic**, and **OpenCV**. The cell performs closed-loop vision-guided picking from a raised-pedestal input tray, loads parts into an interlocked 5-second machining fixture, unloads them onto a high-contrast conveyor, inspects hole counts via overhead vision, and sorts parts into Accept/Reject bins while logging cycle metrics to CSV.

---

## Demo Video & Screenshots

> **Media Setup:** Upload your screenshots and recording into `docs/media/` (or drag and drop them directly into GitHub's web editor), then replace the placeholder lines below with the image tags.

### Full Cycle Demo Video
*Placeholder — drag and drop your `.mp4` demo video here in GitHub's editor, or link a YouTube/Drive recording.*

<!-- Uncomment after uploading docs/media/demo_thumbnail.png:
[![Smart Tending Cell Demo](docs/media/demo_thumbnail.png)](https://github.com/Yashs2024/smart_tending_ws)
-->

### Workcell & Vision Gallery

| Gazebo Workcell Overview | Dual-Camera OpenCV HUD |
| :---: | :---: |
| *Upload `docs/media/workcell_overview.png`* | *Upload `docs/media/dual_camera_hud.png`* |
| *5-DOF arm, raised-pedestal tray, process fixture, navy conveyor & bins* | *CAM 1: Input tray localization \| CAM 2: Hole-count PASS/FAIL* |

| Vertical-Plunge Parallel Grasp | Automated Sorting (Accept / Reject) |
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
        ARM["5-DOF Arm + Linear Parallel-Jaw Gripper<br/>(gz_ros2_control + JointPositionController)"]
        DJ["DetachableJoint Assist<br/>(Bound to wrist link)"]
        CAM1["Camera 1: Input Tray<br/>(/input_camera/image_raw)"]
        CAM2["Camera 2: Inspection<br/>(/inspection_camera/image_raw)"]
        PUSHER["Reject Pusher<br/>(/reject_pusher/cmd_pos)"]
    end

    BRIDGE["ros_gz_bridge"]

    subgraph ROS2["ROS 2 Jazzy Nodes"]
        VIS["tending_vision<br/>(dual_vision_node)"]
        SUP["tending_supervisor<br/>(supervisor_node FSM)"]
        CSV[("cycle_log.csv")]
    end

    CAM1 --> BRIDGE
    CAM2 --> BRIDGE
    BRIDGE --> VIS

    VIS -->|"/tending/input_part_pose<br/>/tending/input_part_count"| SUP
    VIS -->|"/tending/inspection_result<br/>(PASS / FAIL / NONE)"| SUP

    SUP -->|"FollowJointTrajectory<br/>(/arm_group_controller)"| ARM
    SUP -->|"/gripper/cmd_pos<br/>/reject_pusher/cmd_pos"| BRIDGE
    SUP -->|"/tending/attach and detach"| BRIDGE
    BRIDGE --> ARM
    BRIDGE --> PUSHER
    BRIDGE --> DJ
    SUP --> CSV
```

---

## Workcell & Hardware Specifications

| Subsystem | Specification | Key Design Feature |
| :--- | :--- | :--- |
| **Manipulator** | Blue 5-DOF Articulated Arm | Analytical vertical-plunge IK (`j2 + j3 + j5 ≈ π`) for straight `-Z` approach |
| **End-Effector** | Linear Parallel-Jaw Gripper | Prismatic sliding jaws (`0.000–0.022 m`), notched soft-rubber pads, `p_gain=800` + `DetachableJoint` assist |
| **Workpieces** | `36 × 36 × 22 mm` (`60 g`) Machined Blocks | `good_part` (1 center hole = `PASS`), `defect_part` (2 holes = `FAIL`) |
| **Input Tray** | Green Tray with 3 Raised Pedestals | `26 × 26 × 10 mm` pedestals along `r = 0.195 m` arc so jaws drop into free air |
| **Process Fixture** | Enlarged `150 × 150 mm` Bed | Wide `124 × 124 mm` clear gripping zone, 6 mm outer lip, simulated 5s machining cycle |
| **Conveyor Belt** | Matte Industrial Navy Blue (`Z = 0.045 m`) | High brightness contrast against grey blocks for reliable OpenCV segmentation |
| **Sorting System** | Single Reject Pusher + End-of-Belt Drop | `PASS` rides to `Y = -0.49` into Large Green Accept Bin; `FAIL` pushed at `Y = -0.32` into Red Reject Bin |

---

## Supervisory Finite-State Machine (FSM)

The `supervisor_node` runs a closed-loop state machine with Camera 1 pick verification, safety interlock fault-injection/reset services, and exact Gazebo pose readout before unloading the fixture.

```mermaid
stateDiagram-v2
    [*] --> INITIALIZE : Detach all joints and home arm
    INITIALIZE --> DETECT_INPUT : Wait for Camera 1 pose

    DETECT_INPUT --> PICK_PART : Nearest part localized
    PICK_PART --> VERIFY_PICK_CAM1 : Vertical plunge, clamp and attach

    VERIFY_PICK_CAM1 --> PICK_PART : Count unchanged - retry and re-localize
    VERIFY_PICK_CAM1 --> LOAD_FIXTURE : Count dropped - pick verified

    LOAD_FIXTURE --> VERIFY_INTERLOCKS : Place on fixture and retract
    VERIFY_INTERLOCKS --> FAULT_INHIBIT : Fault injected via inject_fault
    FAULT_INHIBIT --> VERIFY_INTERLOCKS : Operator reset via reset_fault

    VERIFY_INTERLOCKS --> PROCESS_TIMED_5S : Interlocks OK
    PROCESS_TIMED_5S --> UNLOAD_TO_CONVEYOR : 5s machining complete

    UNLOAD_TO_CONVEYOR --> CONVEY_TO_INSPECTION : Place on conveyor at Y = 0.02
    CONVEY_TO_INSPECTION --> INSPECT_PART : Advance to Camera 2 at Y = -0.16

    INSPECT_PART --> SORT_ACCEPT_BIN : PASS 1 hole to belt end Y = -0.49
    INSPECT_PART --> SORT_REJECT_BIN : FAIL 2 holes or timeout to pusher Y = -0.32

    SORT_ACCEPT_BIN --> LOG_CSV
    SORT_REJECT_BIN --> LOG_CSV
    LOG_CSV --> DETECT_INPUT : Parts remaining
    LOG_CSV --> ALL_PARTS_COMPLETED : All 3 cycles done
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
│   │       └── workcell_sim.launch.py   # Gazebo Harmonic, spawns & ros_gz_bridge
│   ├── tending_description/
│   │   ├── config/ros2_controllers.yaml # Arm JointTrajectoryController config
│   │   ├── meshes/                      # 5-DOF arm & AR4 gripper STL meshes
│   │   ├── urdf/
│   │   │   ├── tending_arm.urdf.xacro   # Arm + parallel gripper + DetachableJoint
│   │   │   ├── good_part.sdf            # 1-hole machined block (36x36x22mm)
│   │   │   ├── defect_part.sdf          # 2-hole machined block (36x36x22mm)
│   │   │   ├── input_camera.sdf         # Overhead Camera 1
│   │   │   └── inspection_camera.sdf    # Conveyor Camera 2
│   │   └── worlds/
│   │       └── tending_world.sdf        # Table, tray, fixture, navy belt & bins
│   ├── tending_supervisor/
│   │   └── tending_supervisor/
│   │       └── supervisor_node.py       # FSM, vertical-plunge IK, sorting & CSV log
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

While the cell is running, you can inject a fixture interlock fault and clear it via ROS 2 services:

```bash
# Trigger safety inhibit before machining starts
ros2 service call /tending/inject_fault std_srvs/srv/SetBool "{data: true}"

# Perform deliberate operator reset to resume
ros2 service call /tending/reset_fault std_srvs/srv/Trigger "{}"
```

---

## Cycle Telemetry (`cycle_log.csv`)

Every completed part appends a structured record to `~/smart_tending_ws/cycle_log.csv`:

| `cycle_id` | `timestamp` | `part_name` | `det_x` | `det_y` | `interlock_ok` | `inspection` | `destination` | `cycle_time_s` |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `1` | `2026-12-17 19:15:02` | `part_good_1` | `-0.045` | `0.190` | `True` | `PASS` | `ACCEPT_BIN` | `28.45` |

---

## Future Roadmap

- [ ] Add hole-centering concentricity & outer dimensional tolerance checks to Camera 2.
- [ ] Integrate MoveIt 2 for collision-aware trajectory planning around dynamic obstacles.
- [ ] Add a ROS 2 / Web dashboard for real-time OEE, yield rate, and fault monitoring.
- [ ] Deploy kinematics & vision pipeline to physical 5-DOF hardware (ESP32/Arduino servo bridge).
