# Final Project — Reactive Controller Competition in F1Tenth (Sao Paulo Circuit)

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-brightgreen.svg)](https://docs.ros.org/en/humble/)
[![Python](https://img.shields.io/badge/Python-3.10%2B-blue.svg)](https://www.python.org/)
[![F1Tenth](https://img.shields.io/badge/F1Tenth-Gym%20ROS-red.svg)](https://f1tenth.org/)
[![Challenge 1](https://img.shields.io/badge/Challenge%201-10%2F10%20Laps%20(43.09s%20Best)-success.svg)](data/challenge1_static_10_laps.csv)
[![Challenge 2](https://img.shields.io/badge/Challenge%202-4%20Robots%20%E2%89%A510%20Laps%20(60%20Overtakes)-success.svg)](data/challenge2_dynamic_10_laps.csv)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

- **Student:** Prantor Imtiar Rashid
- **Course:** Autonomous Vehicles — Final Project (40 Points)
- **Assigned Track:** **Sao Paulo (Interlagos)** — **Group 5**
- **Simulator:** Official [F1Tenth ROS 2 Simulator (`widegonz/F1Tenth-Repository`)](https://github.com/widegonz/F1Tenth-Repository) extended to support 1–4 simultaneous agents

---

## Table of Contents

1. [Project Overview & Verified Results](#1-project-overview--verified-results)
2. [Track Setup: 5 Static Obstacles & 4-Robot 5.0m Grid](#2-track-setup-5-static-obstacles--4-robot-50m-grid)
3. [Reactive Control Approach & Mathematical Formulation](#3-reactive-control-approach--mathematical-formulation)
4. [ROS 2 System Architecture (1-Car & 4-Car Multi-Agent)](#4-ros-2-system-architecture-1-car--4-car-multi-agent)
5. [Lap Counter, Lap Timer & Overtake Telemetry](#5-lap-counter-lap-timer--overtake-telemetry)
6. [Repository Code Structure](#6-repository-code-structure)
7. [Installation, Build & Execution Instructions](#7-installation-build--execution-instructions)
8. [ROS 2 Bag Recording, Inspection & Replay](#8-ros-2-bag-recording-inspection--replay)
9. [Experimental Results & Video Evidence](#9-experimental-results--video-evidence)
10. [Oral Project Defense Preparation](#10-oral-project-defense-preparation)

---

## 1. Project Overview & Verified Results

This repository delivers a complete, individually engineered **Reactive Follow-the-Gap (FTG) + Symmetric Disparity Extender** autonomous racing stack for the **Sao Paulo (Interlagos)** circuit (`344.27 m` lap length, `2.20 m` median corridor width), validated across both official Final Project competition challenges:

| Metric | Challenge 1 (5 Static Obstacles) | Challenge 2 (4-Robot Dynamic Overtaking) |
| :--- | :---: | :---: |
| **Track Map** | `SaoPaulo_obs_map.png` (5 embedded obstacles) | `SaoPaulo_map.png` (4 robots, `5.00 m` spacing) |
| **Consecutive Laps Completed** | **10 / 10** (strict forward heading) | **Ego: 21**, **Opp1: 10**, **Opp2: 10**, **Opp3: 10** |
| **Total Collisions** | **0** | **0** (across all 4 robots) |
| **Ego Fastest Lap** | **43.090 s** (43.080 s in video render) | **49.540 s** (while overtaking 3 moving robots) |
| **Ego Average Lap** | **43.261 s** | **49.775 s** |
| **Ego Peak Speed** | **9.50 m/s (34.2 km/h)** | **7.40 m/s (26.6 km/h)** |
| **Minimum Safety Clearance** | **0.448 – 0.571 m** around all 5 obstacles | **0.776 m** minimum car-to-car separation |
| **Clean Overtakes (Ego from Rear)** | N/A | **60 total** (`Opp1: 19`, `Opp2: 20`, `Opp3: 21`) |
| **ROS 2 Bag Recorded** | `rosbags/f1tenth_run_01` (156,920 msgs) | `rosbags/f1tenth_run_02` (101,687 msgs) |

---

## 2. Track Setup: 5 Static Obstacles & 4-Robot 5.0m Grid

![Sao Paulo Final Project Track Setup](media/saopaulo_track_setup_overview.png)

### Challenge 1 — 5 Static Obstacles (`maps/SaoPaulo_obs_map.png`)
Five `0.42 m × 0.42 m` static obstacle blocks are embedded directly into the occupancy grid PNG (`0` = occupied, matching `Spielberg_obs_map.png`) by [`scripts/generate_static_obstacle_map.py`](scripts/generate_static_obstacle_map.py), alternating left and right across all sectors so the reactive controller must actively weave around each barrier:

| Obstacle | Arc-Length `s` (m) | Side | Lateral Offset (m) | World Pose `(x, y)` (m) | Verified Min Clearance (m) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **OBS 1** | 20.01 | Left | +0.40 | `(5.602, -19.211)` | **0.500 m** |
| **OBS 2** | 84.78 | Right | -0.40 | `(42.328, 6.630)` | **0.453 m** |
| **OBS 3** | 152.38 | Left | +0.40 | `(19.304, 17.433)` | **0.563 m** |
| **OBS 4** | 250.27 | Right | -0.40 | `(26.763, 43.920)` | **0.448 m** |
| **OBS 5** | 308.66 | Left | +0.40 | `(-2.064, 35.065)` | **0.571 m** |

### Challenge 2 — 4-Robot Consecutive 5.00 m Formation (`data/formation_4cars.json`)
The original robot (`ego_racecar`) starts at the **rear of the formation** (`s = 0.0 m`), behind three additional robots spaced exactly **5.000 m** apart along the Sao Paulo centerline:

| Robot Namespace | Role & Algorithm (Part 1) | Arc-Length `s` | World Pose `(x, y, θ)` | Distance from Previous |
| :--- | :--- | :---: | :---: | :---: |
| `ego_racecar` | **Rear (Overtaker)** — Follow-the-Gap + Disparity Extender | `0.0 m` | `(0.0000, 0.0000, -1.3134)` | — |
| `opp1_racecar` | **Opponent 1** — PID Right-Wall Follower (`4.2 m/s`) | `5.0 m` | `(1.2457, -4.8423, -1.3033)` | **5.000 m** |
| `opp2_racecar` | **Opponent 2** — PID Right-Wall Follower (`4.3 m/s`) | `10.0 m` | `(2.5782, -9.6614, -1.3058)` | **5.000 m** |
| `opp3_racecar` | **Opponent 3** — PID Right-Wall Follower (`4.4 m/s`) | `15.0 m` | `(3.8923, -14.4856, -1.3027)` | **5.000 m** |

---

## 3. Reactive Control Approach & Mathematical Formulation

Both controllers are **100% purely reactive** (computing steering and velocity exclusively from live 2D `LaserScan` readings without global path cheating):

### A. Ego Controller — 7-Stage Follow-the-Gap + Symmetric Disparity Extender (`reactive_ftg_controller.py`)

1. **Frontal FOV Windowing & Sanitization:** Crops the 1080-beam LiDAR scan to the frontal cone `[-67.5°, +67.5°]` (`135°` total) and clamps `NaN`/`±∞` to `[0, 10.0 m]`.
2. **5-Point Moving Average Smoothing:** Filters single-ray quantization noise via convolution `r_smooth[i] = (1/5) Σ r[i+m]`.
3. **Symmetric UNC Disparity Extender (Non-Cascading):** Detects depth jumps `|r_smooth[i+1] - r_smooth[i]| > 0.35 m` on the immutable smoothed scan and extends the closer range across the vehicle's virtual half-width (`W_half = 0.30 m`):
   $$\Delta\theta = \arctan\!\left(\frac{W_{half}}{d_{closer}}\right), \qquad N_{ext} = \left\lceil\frac{\Delta\theta}{\Delta\alpha}\right\rceil$$
   Reading disparities from the unmodified `smoothed` array guarantees exact left/right symmetry and prevents rising-edge cascade wipeouts on right-side obstacles.
4. **Forward-Prioritized Dynamic Safety Bubble:** Zeros rays within `R_bubble = 0.38 m` (`N_b = ceil(arcsin(R_bubble / d_min) / Δα)`) around both the global closest obstacle and the closest obstacle inside the central `[-38°, +38°]` forward cone.
5. **Adaptive Depth-Aware Gap Detection & Hybrid Target Blending:** Computes an adaptive threshold `τ = min(3.4 m, 0.52 · P95(proc))` so mid-corridor obstacles and slower robots split the open passing lane **3.4+ meters early** instead of waiting until `< 1.15 m`. Selects the widest navigable gap and blends gap center (`α = 0.70`) with deepest beam (`1 - α = 0.30`) to eliminate straightaway zigzagging.
6. **Lateral Tail-Strike Guard & Slew-Rate Limiter:** Monitors side beams (`|angle| > 65°`); if lateral wall clearance drops below `0.28 m`, dampens aggressive turn-in steering (`× 0.45`) to protect rear wheels from clipping inside apexes. Clamps steering slew rate to `0.16 rad/step` and actuator bounds `±0.4189 rad`.
7. **Curvature Speed Law + Kinematic Lookahead Braking (+ TTC Guard in Multi-Agent Mode):**
   $$v_{brake} = \sqrt{v_{min}^2 + 2\,a_{brake}\,(d_{eff} - d_{margin})}$$
   In Challenge 2, an additional frontal cone proximity guard (`ttc_slow_dist = 1.8 m`, `ttc_stop_dist = 0.52 m`) prevents rear-end collisions when closing rapidly on traffic in tight chicanes.

### B. Opponent Controllers — Part 1 Lab 3 Two-Beam PID Right-Wall Follower (`reactive_wall_follower.py`)

Each of the 3 opponent robots independently runs the Part 1 reactive two-beam LiDAR wall-follower (`b` at `-90°`, `a` at `-45°`, `θ = 45°`):
$$\alpha = \arctan\!\left(\frac{a\cos\theta - b}{a\sin\theta}\right), \quad D_{t+1} = b\cos\alpha + L\sin\alpha, \quad e_t = d_{ref} - D_{t+1}$$
$$\delta_t = K_p e_t + K_d (e_t - e_{t-1})$$
tracking `d_ref = 0.46 m` along the right boundary with an independent forward proximity speed guard so all 3 opponents drive smoothly and collision-free across 10+ laps while leaving a realistic passing corridor for Ego to overtake reactively.

---

## 4. ROS 2 System Architecture (1-Car & 4-Car Multi-Agent)

We upgraded `f1tenth_gym_ros/gym_bridge.py` (backed up in [`simulator_patch/`](simulator_patch/)) from the default 1–2 agent limit to support **1 to 4 simultaneous F1Tenth vehicles**, complete with individual namespaces, LiDAR topics, Ackermann drive commands, odometry, TF trees, and distinct color-coded RViz2 xacro models:

```text
+-----------------------------------------------------------------------+
|          f1tenth_gym_ros / gym_bridge (num_agent: 1 or 4)             |
|   Map: SaoPaulo_obs_map (Ch.1) | SaoPaulo_map + 4-Car Grid (Ch.2)     |
+-----------------------------------------------------------------------+
   | /scan, /ego_racecar/odom            | /opp{1,2,3}_scan, /opp{1,2,3}_racecar/odom
   v                                     v
+-----------------------------------------------------------------------+
|  static_ftg_node (Ch.1)  OR  multi_agent_ftg_node (Ch.2)              |
|  - ReactiveFTGController (Ego) + 3x ReactiveWallFollower (Opps)       |
|  - LapTracker (Spatial Hysteresis Lap Counter + Microsecond Timer)    |
|  - OvertakeTracker (Centerline Arc-Length Pass Detector)              |
+-----------------------------------------------------------------------+
   | /drive, /opp{1,2,3}_drive           | /ftg_hud_marker, /ftg_path, /tf
   v                                     v
+------------------------+     +----------------------------------------+
|  F1Tenth Simulator     |     |   RViz 2 + ros2 bag record -a          |
+------------------------+     +----------------------------------------+
```

---

## 5. Lap Counter, Lap Timer & Overtake Telemetry

Implemented in [`f1tenth_final_project_saopaulo/lap_tracker.py`](f1tenth_final_project_saopaulo/lap_tracker.py):

- **Automatic Lap Counter (`LapTracker`):** Uses two-stage spatial hysteresis (`arm_distance_m = 15.0 m`, `gate_radius_m = 2.4–2.6 m`) plus a `15.0 s` temporal debounce filter and forward-heading check (`cos(θ - θ_start) > 0.5`, `315 m ≤ lap_dist ≤ 365 m`) to prevent false triggers or reverse-lap counting.
- **Lap Timer & CSV Logger:** Records exact lap-by-lap durations, cumulative distance, average speed, and rolling fastest lap to CSV (`data/challenge1_static_10_laps.csv` and `data/challenge2_dynamic_10_laps.csv`) and publishes a live 3D floating RViz HUD (`/ftg_hud_marker`).
- **Overtake Detector (`OvertakeTracker`):** Projects all 4 vehicles onto `SaoPaulo_centerline.csv`, unwraps cyclic arc-length progress, and logs every clean Ego pass to `data/challenge2_overtakes.csv`.

---

## 6. Repository Code Structure

```text
f1tenth_final_project_saopaulo/
├── README.md                                  # Complete project tutorial & results
├── package.xml / setup.py / setup.cfg         # ROS 2 Humble ament_python package
├── f1tenth_final_project_saopaulo/
│   ├── reactive_ftg_controller.py             # 7-Stage FTG + Symmetric Disparity Extender
│   ├── reactive_wall_follower.py              # Part 1 Lab 3 Two-Beam PID Wall Follower
│   ├── lap_tracker.py                         # Lap Counter, Lap Timer & Overtake Detector
│   ├── static_ftg_node.py                     # ROS 2 Node — Challenge 1 (5 Static Obstacles)
│   └── multi_agent_ftg_node.py                # ROS 2 Node — Challenge 2 (4-Robot Overtaking)
├── config/
│   ├── sim_challenge1_static.yaml             # 1-agent bridge config (SaoPaulo_obs_map)
│   └── sim_challenge2_dynamic_4cars.yaml      # 4-agent bridge config (5.0m grid, Ego rear)
├── launch/
│   ├── challenge1_static.launch.py            # Full ROS 2 + RViz2 launch for Challenge 1
│   └── challenge2_dynamic.launch.py           # Full ROS 2 + RViz2 launch for Challenge 2
├── maps/
│   ├── SaoPaulo_map.{png,yaml}                # Clean official Sao Paulo track
│   ├── SaoPaulo_obs_map.{png,yaml}            # Sao Paulo track with 5 static obstacles
│   └── SaoPaulo_centerline.csv                # Track centerline waypoints (344.27 m)
├── simulator_patch/
│   ├── gym_bridge.py                          # Multi-agent (1..4) f1tenth_gym_ros bridge
│   └── opp{1,2,3}_racecar.xacro               # Color-coded RViz2 robot models
├── scripts/
│   ├── generate_static_obstacle_map.py        # Reproducible 5-obstacle map & 5m grid generator
│   ├── render_challenge1_video.py             # HD 1280x720 10-lap video renderer (Ch. 1)
│   ├── render_challenge2_video.py             # HD 1280x720 4-robot video renderer (Ch. 2)
│   ├── record_rosbag.sh                       # Interactive ros2 bag record -a wrapper
│   ├── replay_rosbag.sh                       # Interactive ros2 bag info & play wrapper
│   └── run_and_record_rosbags.sh              # Automated headless build + rosbag capture
├── test/
│   ├── verify_challenge1_static.py            # Automated 10-lap physics verification (Ch. 1)
│   └── verify_challenge2_dynamic.py           # Automated 4-robot 10-lap verification (Ch. 2)
├── data/
│   ├── static_obstacles.json                  # Exact coordinates of the 5 static obstacles
│   ├── formation_4cars.json                   # Exact 5.000m spaced 4-robot grid poses
│   ├── challenge1_static_10_laps.csv          # Challenge 1 lap-by-lap timing records
│   ├── challenge2_dynamic_10_laps.csv         # Challenge 2 Ego lap-by-lap timing records
│   └── challenge2_overtakes.csv               # All 60 clean overtake events with timestamps
├── rosbags/
│   ├── f1tenth_run_01/                        # Recorded ROS 2 bag (Challenge 1)
│   ├── f1tenth_run_01_info.txt                # Verified `ros2 bag info f1tenth_run_01`
│   ├── f1tenth_run_02/                        # Recorded ROS 2 bag (Challenge 2)
│   └── f1tenth_run_02_info.txt                # Verified `ros2 bag info f1tenth_run_02`
├── media/
│   ├── Challenge1_Static_Obstacles_10_Laps_SaoPaulo.mp4
│   ├── Challenge2_Dynamic_Overtaking_4Robots_10_Laps_SaoPaulo.mp4
│   ├── saopaulo_track_setup_overview.png
│   ├── challenge1_10_laps_proof.png
│   ├── challenge2_overtake_action_proof.png
│   └── challenge2_10_laps_proof.png
└── docs/
    └── ORAL_DEFENSE_GUIDE.md                  # Comprehensive Q&A guide for oral defense
```

---

## 7. Installation, Build & Execution Instructions

### 7.1 Prerequisites
- **Ubuntu 22.04 LTS** with **ROS 2 Humble**
- Official simulator installed per [`widegonz/F1Tenth-Repository`](https://github.com/widegonz/F1Tenth-Repository) in `~/F1Tenth-Repository`

### 7.2 Apply Multi-Agent Patch, Link Package & Build Workspace
```bash
# 1. Copy 5-obstacle map & 4-agent bridge patch into F1Tenth-Repository
cp maps/SaoPaulo_obs_map.* ~/F1Tenth-Repository/src/f1tenth_gym_ros/maps/
cp simulator_patch/gym_bridge.py ~/F1Tenth-Repository/src/f1tenth_gym_ros/f1tenth_gym_ros/
cp simulator_patch/opp*_racecar.xacro ~/F1Tenth-Repository/src/f1tenth_gym_ros/launch/

# 2. Link this ROS 2 package into ~/F1Tenth-Repository/src/
ln -sfn "$(pwd)" ~/F1Tenth-Repository/src/f1tenth_final_project_saopaulo

# 3. Build with colcon
source /opt/ros/humble/setup.bash
cd ~/F1Tenth-Repository
colcon build --packages-select f1tenth_gym_ros f1tenth_final_project_saopaulo --symlink-install
source install/setup.bash
```

### 7.3 Launch Challenge 1 (5 Static Obstacles + RViz2 + Lap Counter/Timer)
```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
ros2 launch f1tenth_final_project_saopaulo challenge1_static.launch.py
```

### 7.4 Launch Challenge 2 (4 Robots in 5.0m Formation + Overtaking + RViz2)
```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
ros2 launch f1tenth_final_project_saopaulo challenge2_dynamic.launch.py
```

### 7.5 Run Headless Automated Physics Verification (10 Laps Each)
```bash
python3 test/verify_challenge1_static.py
python3 test/verify_challenge2_dynamic.py
```

---

## 8. ROS 2 Bag Recording, Inspection & Replay

In a second terminal while either challenge is running:

### Record All Available Topics
```bash
mkdir -p rosbags && cd rosbags
ros2 bag record -a -o f1tenth_run_01
```
Press **`Ctrl + C`** when finished to flush and close the bag cleanly inside `rosbags/f1tenth_run_01/`. (Helper script: `./scripts/record_rosbag.sh f1tenth_run_01`.)

### Inspect Recorded Bag (`ros2 bag info`)
```bash
ros2 bag info rosbags/f1tenth_run_01
```
Verified excerpt from [`rosbags/f1tenth_run_01_info.txt`](rosbags/f1tenth_run_01_info.txt):
```text
Files:             f1tenth_run_01_0.db3
Bag size:          36.9 MiB
Storage id:        sqlite3
Duration:          49.458s
Messages:          156920
Topics recorded:   /scan (12,374), /ego_racecar/odom (12,365), /drive (34,717),
                   /tf (49,460), /ftg_hud_marker (22,350), /ftg_target_marker (22,349),
                   /ftg_path (1,601), /ftg_trajectory_marker (1,601), /tf_static (1)
```

### Replay Recorded Bag (Real-Time or Half Speed)
```bash
# Real-time replay
ros2 bag play rosbags/f1tenth_run_01

# Half-speed slow-motion replay for cornering & overtaking analysis
ros2 bag play rosbags/f1tenth_run_01 --rate 0.5
```

---

## 9. Experimental Results & Video Evidence

### Challenge 1 — 5 Static Obstacles (10 Collision-Free Laps)
- **Video Evidence:** [`media/Challenge1_Static_Obstacles_10_Laps_SaoPaulo.mp4`](media/Challenge1_Static_Obstacles_10_Laps_SaoPaulo.mp4)
- **CSV Telemetry:** [`data/challenge1_static_10_laps.csv`](data/challenge1_static_10_laps.csv)

![Challenge 1 — 10 Collision-Free Laps Proof](media/challenge1_10_laps_proof.png)

| Lap | Lap Time (s) | Best So Far (s) | Lap Distance (m) | Avg Speed (m/s) | Collisions |
| :---: | :---: | :---: | :---: | :---: | :---: |
| 1 | 43.500 | 43.500 | 337.03 | 7.75 | 0 |
| 2 | 43.130 | 43.130 | 339.38 | 7.87 | 0 |
| 3 | 43.280 | 43.130 | 339.46 | 7.84 | 0 |
| 4 | 43.290 | 43.130 | 339.43 | 7.84 | 0 |
| 5 | 43.110 | 43.110 | 339.43 | 7.87 | 0 |
| 6 | 43.430 | 43.110 | 339.63 | 7.82 | 0 |
| **7 (Best)** | **43.090** | **43.090** | **339.40** | **7.88** | **0** |
| 8 | 43.150 | 43.090 | 339.42 | 7.87 | 0 |
| 9 | 43.330 | 43.090 | 339.44 | 7.83 | 0 |
| 10 | 43.300 | 43.090 | 339.40 | 7.84 | 0 |

### Challenge 2 — 4-Robot Dynamic Overtaking (All 4 Robots >= 10 Collision-Free Laps)
- **Video Evidence:** [`media/Challenge2_Dynamic_Overtaking_4Robots_10_Laps_SaoPaulo.mp4`](media/Challenge2_Dynamic_Overtaking_4Robots_10_Laps_SaoPaulo.mp4)
- **CSV Telemetry:** [`data/challenge2_dynamic_10_laps.csv`](data/challenge2_dynamic_10_laps.csv) & [`data/challenge2_overtakes.csv`](data/challenge2_overtakes.csv)

| Overtake Action (Chase Cam) | All 4 Robots >= 10 Laps Completed |
| :---: | :---: |
| ![Challenge 2 Overtake Action](media/challenge2_overtake_action_proof.png) | ![Challenge 2 10 Laps Proof](media/challenge2_10_laps_proof.png) |

- **Ego Laps 1–10 Times (s):** `49.650`, `50.030`, **`49.540` (Best)**, `49.980`, **`49.540`**, `49.800`, `49.660`, `49.870`, `49.630`, `49.820`
- **All 4 Robots Final Lap Counts (0 Collisions):** `ego_racecar: 21`, `opp1_racecar: 10`, `opp2_racecar: 10`, `opp3_racecar: 10`
- **Total Clean Overtakes by Ego:** **60** (`opp1: 19`, `opp2: 20`, `opp3: 21`) with **0.776 m** minimum car-to-car clearance.

---

## 10. Oral Project Defense Preparation

See [`docs/ORAL_DEFENSE_GUIDE.md`](docs/ORAL_DEFENSE_GUIDE.md) for detailed technical answers covering ROS 2 architecture, symmetric Disparity Extender math, adaptive depth-aware gap splitting, PID wall-following opponents, spatial-hysteresis lap counting, and `ros2 bag` workflows.
