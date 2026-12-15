# Ramu — Open-Source Modular Dual-Arm Mobile Fetch Robot

**Ramu** *(named after the warm, classic Indian household helper "Ramu Kaka")* is an affordable, modular, open-source autonomous home robot designed around **Print-First Stacked 2020** extrusions, **3-wheel `120°` holonomic omni locomotion**, **Dual-Interlock Zero-Volt Auto-Docking**, **ROS 2 Humble (SLAM Toolbox + Nav2)**, and a plug-and-play **Stage-2 upgrade** for a `1.2 m` `4040` mast + dual open-source **SO-101** manipulator arms.

> **Using an AI coding assistant?** Point it to [`LLM.txt`](LLM.txt) — it contains the full locked architecture, exact ordered BOM, ESP32-S3 GPIO pinout, and next steps.

---

## Repository Structure

```text
ramu/
├── README.md                              # Project overview & quick start
├── LICENSE                                # MIT License
├── LLM.txt                                # Master architecture, BOM & pinout handoff for LLMs/contributors
├── docs/                                  # Interactive HTML guides (open directly in any browser)
│   ├── ramu_robot_blueprint.html         # Complete Stage 1 + Stage 2 mechanical & electrical blueprint
│   ├── ramu_stage1_order_list.html       # Stage-1 BOM, India vendor links & Zero-Volt Dock schematic
│   └── ramu_ros2_learning_guide.html     # First-principles ROS 2 guide (Sim vs Real, TF2, SLAM, Nav2, Omni math)
├── cad/                                   # Zero-license parametric CAD (Build123d / OpenCASCADE)
│   ├── ramu_stage1_base.py               # Stage-1 autonomous base parametric CAD script
│   ├── ramu_build123d.py                 # Stage-2 full assembly (mast + Z-lift + dual SO-101 arms)
│   ├── ramu_stage1_structure.step        # Verified Stage-1 structural B-Rep (0 clashes, 25/25 solids)
│   ├── ramu_stage1_full.step             # Full color Stage-1 base + dock visualization STEP
│   ├── ramu_structure.step               # Verified Stage-2 structural B-Rep (0 clashes, 33/33 solids)
│   ├── stl_stage1/                        # Ready-to-slice Stage-1 STLs (all <= 220x220 mm bed)
│   └── stl/                               # Ready-to-slice Stage-2 STLs (all <= 220x220 mm bed)
└── ros2_ws/
    └── src/
        └── ramu_sim/                     # ROS 2 Humble Gazebo + SLAM Toolbox + Nav2 + Auto-Docking package
```

---

## Key Design Highlights

* **2-Stage Modularity (Zero Wasted Parts):** Build & validate **Stage 1** (autonomous omni base + SLAM + Nav2 + 180° auto-docking, ~₹27.6k INR) first, then drop the Stage-2 `4040` mast & dual **SO-101** arms straight into the already-installed `PETG_Mast_BaseSaddle`.
* **Print-First Stacked 2020 Frame:** Only **4 straight cuts** from two `1 m` `2020` T-slot bars, zero butt-joints, zero L-brackets — 3D-printed PETG saddles lock the frame square.
* **3-Wheel `120°` Holonomic Omni (No Caster Needed):** 100% floor contact on uneven tile floors with zero suspension, clean 3-DOF odometry, and sideways strafing.
* **Off-Board Wi-Fi Compute:** Heavy ROS 2 / SLAM / Nav2 runs on an Ubuntu 22.04 desk server over home Wi-Fi; the on-robot **ESP32-S3 N16R8** runs motor PID, sensors, and a **300 ms Wi-Fi watchdog + onboard local E-stop** (NC bumper + 6× `VL53L0X` + `HC-SR04`).
* **Dual-Interlock Zero-Volt Wall Dock:** `0.00V` on both wall dock and robot pads when undocked (`MC-38` reed switch + recessed `SS-5GL` plunger in series on dock; `15A` ideal diode + `10A` fuse on robot).

---

## Quick Start

### 1. Regenerate CAD & 3D-Print STLs (Build123d)
```bash
pip install build123d
python3 cad/ramu_stage1_base.py   # Exports cad/ramu_stage1_*.step & cad/stl_stage1/*.stl
python3 cad/ramu_build123d.py     # Exports cad/ramu_structure.step & cad/stl/*.stl
```
*(Optional: To include the full dual SO-101 arm meshes in `ramu_full_assembly.step`, place the upstream open-source `SO101_Assembly.step` in `cad/so101/`.)*

### 2. Run the ROS 2 Humble Simulation (Ubuntu 22.04)
```bash
sudo apt install -y \
  ros-humble-desktop ros-humble-gazebo-ros-pkgs ros-humble-navigation2 \
  ros-humble-nav2-bringup ros-humble-slam-toolbox ros-humble-robot-localization \
  ros-humble-xacro python3-colcon-common-extensions

source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash

# Launch 2-room apartment Gazebo world + SLAM Toolbox + Holonomic Nav2 + Auto-Dock + RViz2
ros2 launch ramu_sim ramu_sim.launch.py
```
**Test Auto-Docking in a second terminal:**
```bash
ros2 service call /ramu/start_dock std_srvs/srv/Trigger
```

---

## License
Released under the [MIT License](LICENSE).
