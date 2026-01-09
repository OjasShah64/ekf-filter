# Closed-Loop Autonomous Navigation with Custom C++ State Estimation
## Project Brief & 2.5-Week Implementation Plan

---

## Executive Summary

This project develops a **production-grade Extended Kalman Filter (EKF)** in C++ that fuses noisy sensor data (IMU, wheel odometry) to produce a clean state estimate. The filtered odometry is then integrated with the **ROS 2 Navigation Stack (Nav2)** to enable a mobile robot to autonomously navigate a simulated environment with high precision despite sensor noise.

**Key Deliverables:**
- Custom C++ EKF implementation using the Eigen library
- Integration with ROS 2 Nav2 for autonomous navigation
- Closed-loop validation in NVIDIA Isaac Sim
- Quantitative metrics (RMSE, covariance visualization)
- Production-ready code with documentation

**Target Audience:** SpaceX (GNC), Skydio (Autonomy), Tesla (State Estimation), Draper Labs

**Timeline:** 2.5 weeks (~4-5 hours/day) | **Budget:** $0 (fully simulation-based)

---

## Problem Statement

### The Challenge
Most autonomous robots suffer from **localization drift**. Raw sensor data (wheel encoders, IMU) is noisy:
- Wheel encoders accumulate drift over time (dead reckoning)
- IMU bias causes acceleration to integrate into velocity error
- GPS signals (when available) are intermittent and delayed

Without a principled way to **fuse** these sensors, robots either:
1. Trust the wrong sensor and crash
2. Accumulate error and get lost
3. Require expensive, high-precision sensors

### The Solution
An **Extended Kalman Filter (EKF)** solves this mathematically by:
1. **Predicting** the next state using motion models (wheel odometry)
2. **Updating** the prediction using measurement data (GPS, IMU)
3. **Maintaining uncertainty** (covariance) to know how much to trust each sensor

### Why This Project Matters
- **For Robotics:** EKF is the foundation of every autonomous system (Tesla Autopilot uses Kalman filters, SpaceX uses them for rocket guidance)
- **For Your Resume:** Shows you understand both the math (linear algebra, probability) AND the engineering (C++, real-time systems)
- **For Interviews:** This is a core topic in technical interviews at autonomy companies

---

## Architecture

### System Block Diagram

```
ISAAC SIM (Physics World)
├─ Ground Truth Position (/gt_pose)
├─ Noisy IMU data (/imu/data)
└─ Noisy Odometry (/odom/raw)
        ↓
C++ EKF Node (Your Code)
├─ Predict: P = F*P*F^T + Q
├─ Update: K = P*H^T / (H*P*...)
└─ State: [x, y, theta, vx, vy, omega]
        ↓
Output: /odometry/filtered (Clean pose + covariance)
        ↓
ROS 2 Nav2 Stack
├─ Planner: Dijkstra/A* pathfinding
├─ Controller: DWA (Dynamic Window)
└─ Goal: /goal_pose
        ↓
Isaac Sim Robot (Differential Drive)
└─ Executes cmd_vel → Updates pose
        ↓ (Feedback Loop)
Back to IMU/Odom sensors
```

### Core Components

1. **Isaac Sim Environment**
   - Differential-drive robot with simulated IMU and wheel encoders
   - Synthetic sensor noise (Gaussian + bias)
   - Static obstacles and narrow passages (to test navigation)
   - Real-time clock synchronized with ROS 2

2. **Your C++ EKF Node**
   - Subscribes to: `/imu/data`, `/odom/raw`, `/tf` (ground truth for validation)
   - Publishes: `/odometry/filtered`, `/odometry/filtered/covariance`
   - State vector: `[x, y, theta, vx, vy, vtheta]` (6D)
   - Process model: Constant velocity motion
   - Measurement models: Direct position from odom, angular velocity from IMU

3. **ROS 2 Navigation Stack (Nav2)**
   - Uses `/odometry/filtered` as the robot's localization source
   - Generates and executes paths to goal locations
   - Reports success/failure metrics

---

## Tech Stack

### Required Software (All Free/Open-Source)

| Component | Tool | Version | Purpose |
|-----------|------|---------|---------|
| Simulation | NVIDIA Isaac Sim | Latest | Physics simulation, sensor simulation |
| Middleware | ROS 2 | Humble/Jazzy | Message passing, tools |
| Navigation | Nav2 | Humble/Jazzy compatible | Path planning & control |
| Math Library | Eigen 3 | 3.4+ | Linear algebra (matrices, vectors) |
| Visualization | Rviz2 | Humble/Jazzy | 3D visualization |
| Build System | CMake | 3.20+ | C++ project compilation |
| Language | C++ | C++17 | Core EKF implementation |
| Scripting | Python 3 | 3.10+ | Environment setup, data logging |

### Development Environment
- **OS:** Ubuntu 22.04 LTS (native or WSL2 on Windows)
- **GPU:** Optional but recommended (RTX 3050+ for Isaac Sim)
- **IDE:** VS Code + ROS Extension or CLion
- **Git:** For version control

### Key Dependencies
```bash
rosdep install --from-paths src --ignore-src -r -y
```

Includes: tf2, tf2_ros, geometry_msgs, sensor_msgs, nav_msgs, rclcpp, eigen_conversions

---

## Implementation Details

### State Vector Definition
```
x_k = [p_x, p_y, theta, v_x, v_y, omega]^T

p_x, p_y:   Robot position in map frame (meters)
theta:      Robot heading (radians)
v_x, v_y:   Linear velocity components (m/s)
omega:      Angular velocity (rad/s)
```

### Process Model (Prediction)
```
x_k+1 = F * x_k + w

F = [1  0  0  dt  0   0]
    [0  1  0  0   dt  0]
    [0  0  1  0   0   dt]
    [0  0  0  1   0   0]
    [0  0  0  0   1   0]
    [0  0  0  0   0   1]

Q = diag([σ_p, σ_p, σ_θ, σ_v, σ_v, σ_ω])
```

### Measurement Model (Update)
**Odometry:** z_odom = [x, y, theta]
- H_odom = [[1,0,0,0,0,0], [0,1,0,0,0,0], [0,0,1,0,0,0]]
- R_odom = diag([σ_odom_x, σ_odom_y, σ_odom_θ])

**IMU:** z_imu = [ax, ay, ωz]
- Used to update velocity estimates

### Covariance Propagation
```
P_predict = F * P * F^T + Q
K = P_predict * H^T * (H * P_predict * H^T + R)^-1
P_update = (I - K*H) * P_predict
x_update = x_predict + K * (z - H * x_predict)
```

---

## Daily Checklist: 2.5-Week Sprint

### WEEK 1: Environment & Baseline Setup

**Day 1-2: Isaac Sim & ROS 2 Integration (4-5 hours)**
- [ ] Install NVIDIA Isaac Sim (latest version) and verify it runs
- [ ] Install ROS 2 Humble/Jazzy with all required packages
- [ ] Complete NVIDIA's official "ROS 2 Navigation in Isaac Sim" tutorial
- [ ] Verify robot can move in Isaac Sim using teleop commands
- **Milestone:** Robot responds to `/cmd_vel` commands in Rviz

**Day 3-4: Sensor Noise & Data Streams (4-5 hours)**
- [ ] Write Python script (noise_injector.py) that:
  - [ ] Subscribes to ground truth pose from Isaac Sim
  - [ ] Adds Gaussian noise to IMU (σ = 0.1 m/s²)
  - [ ] Adds Gaussian noise to encoder drift (σ = 0.05 m)
  - [ ] Publishes to `/imu/data` and `/odom/raw`
- [ ] Visualize raw (noisy) odometry vs. ground truth in Rviz
- **Milestone:** Red "noisy" line jumps around green "truth" line in Rviz

**Day 5: Project Setup & ROS 2 Package Structure (3 hours)**
- [ ] Create ROS 2 C++ package: `ros2 pkg create ekf_state_estimator --build-type ament_cmake`
- [ ] Set up CMakeLists.txt with Eigen, rclcpp, sensor_msgs, geometry_msgs, nav_msgs, tf2, tf2_ros
- [ ] Create skeleton EKF node class
- **Milestone:** Package compiles with `colcon build` (empty implementation)

### WEEK 2: Core EKF Implementation

**Day 6-7: Linear Algebra & Matrix Operations (5 hours)**
- [ ] Write helper functions using Eigen:
  - [ ] `predictStep()`: Implement x = F*x + w and P = F*P*F^T + Q
  - [ ] `jacobianF()`: Compute Jacobian of motion model
  - [ ] `jacobianH()`: Compute Jacobian of measurement model
- [ ] Add unit tests to verify matrix dimensions and operations
- **Milestone:** Standalone EKF functions compile and run basic matrix math

**Day 8-9: Measurement Update (Update Step) (5 hours)**
- [ ] Implement core EKF update equation:
  ```cpp
  K = P_pred * H.transpose() * (H * P_pred * H.transpose() + R).inverse();
  x_updated = x_pred + K * (z - H * x_pred);
  P_updated = (I - K * H) * P_pred;
  ```
- [ ] Handle two measurement types:
  - [ ] Odometry callback: Updates position and heading
  - [ ] IMU callback: Updates velocity estimates
- [ ] Add logging to print state estimates for debugging
- **Milestone:** EKF node processes one measurement type correctly

**Day 10-11: ROS 2 Node Integration (5 hours)**
- [ ] Create ROS 2 callbacks for:
  - [ ] `/imu/data` (sensor_msgs::msg::Imu)
  - [ ] `/odom/raw` (nav_msgs::msg::Odometry)
  - [ ] `/tf` (for ground truth validation)
- [ ] Publish filtered output to `/odometry/filtered` (nav_msgs::msg::Odometry)
- [ ] Handle timing: sync IMU and Odom at different rates (e.g., 50Hz fusion update)
- [ ] Add TF2 broadcaster to publish `/map` → `/base_link` transform
- **Milestone:** Rviz shows both raw and filtered odometry; they look different

**Day 12: Covariance & Uncertainty Visualization (3 hours)**
- [ ] Publish covariance ellipses to Rviz (geometry_msgs::msg::PoseWithCovariance)
- [ ] Implement helper to visualize 2D Gaussian as ellipse (scale principal axes by √λ)
- [ ] Tune process noise (Q) and measurement noise (R) to see ellipse changes
- **Milestone:** Shrinking uncertainty bubble visible in Rviz as filter converges

### WEEK 2.5: Validation & Navigation Integration

**Day 13-14: Quantitative Validation (4 hours)**
- [ ] Write validation node that compares:
  - [ ] Raw odometry RMSE vs. ground truth
  - [ ] Your filtered estimate RMSE vs. ground truth
  - [ ] Expected improvement: 40-60% reduction in RMSE
- [ ] Log metrics to CSV and plot (matplotlib or plotly)
- [ ] Verify filter does NOT diverge (covariance stays bounded)
- **Milestone:** Data sheet showing "Raw RMSE: 0.42m → Filtered RMSE: 0.18m"

**Day 15: Nav2 Integration Setup (3 hours)**
- [ ] Configure Nav2 to use `/odometry/filtered` as localization source
- [ ] Copy Nav2 config files from Isaac Sim example:
  - [ ] `nav2_params.yaml` (costmap, planner, controller settings)
  - [ ] `rviz_config.rviz` (preconfigured Rviz layout)
- [ ] Launch Nav2 stack alongside EKF node
- [ ] Set initial pose estimate in Rviz (2D Pose Estimate tool)
- **Milestone:** Nav2 starts; costmap and global planner visible in Rviz

**Day 16: Closed-Loop Testing (4 hours)**
- [ ] Send goal pose to Nav2 (e.g., "Go to (3, 2)" in map frame)
- [ ] Observe robot navigate using filtered odometry
- [ ] Test multiple scenarios:
  - [ ] Simple straight-line navigation
  - [ ] Navigation through narrow doorway
  - [ ] Navigation with Gaussian noise ON
  - [ ] Navigation with Gaussian noise OFF
- **Milestone:** Robot successfully reaches goal despite sensor noise

**Day 17: Bug Fixes & Tuning (3 hours)**
- [ ] Debug any divergence or instability
- [ ] Tune Q and R matrices for optimal filtering performance
- [ ] Run multiple trials and collect statistics
- **Milestone:** Consistent performance across 5+ test runs

**Day 18-19: Documentation & Visualization (4 hours)**
- [ ] Write README.md with:
  - [ ] Architecture diagram
  - [ ] How to run the project
  - [ ] EKF algorithm explanation and parameters
  - [ ] Results and metrics
- [ ] Create 30-second demo video showing:
  - [ ] Split screen: Isaac Sim (left) + Rviz (right)
  - [ ] Noisy vs. filtered vs. ground truth
  - [ ] Successful navigation to goal
- [ ] Generate plots:
  - [ ] Position error over time
  - [ ] Covariance traces (diagonal elements)
  - [ ] RMSE comparison (raw vs. filtered)
- **Milestone:** Polished GitHub repo with video and docs

**Day 20: Final Testing & Code Cleanup (3 hours)**
- [ ] Run final end-to-end test: startup → navigation → success
- [ ] Code review: Remove debug prints, add comments, fix formatting
- [ ] Verify CMakeLists.txt and package.xml are correct
- [ ] Test that fresh `colcon build` succeeds with no warnings
- [ ] Push to GitHub with clear commit message
- **Milestone:** Production-ready code; ready for portfolio

---

## Key Success Metrics

By Day 20, you should have:

| Metric | Target | How to Measure |
|--------|--------|-----------------|
| Localization RMSE (filtered) | < 0.20m | Compare `/odometry/filtered` vs. `/gt_pose` |
| RMSE Improvement | 40-60% | (Raw RMSE - Filtered RMSE) / Raw RMSE |
| Filter Convergence | < 10 seconds | Covariance trace decrease over time |
| Navigation Success Rate | 95%+ | 20 navigation trials, count successes |
| Code Quality | 0 warnings | `colcon build` output clean |
| Documentation | Complete | README + code comments + math explanation |

---

## Deliverables & Resume Bullets

### GitHub Artifacts
1. Source Code: Clean C++ EKF implementation
2. CMakeLists.txt & package.xml: Reproducible build
3. Launch files: ekf_node.launch.py and nav2_sim.launch.py
4. Config files: ekf_params.yaml (Q, R matrices)
5. Data & Plots: CSV logs + matplotlib visualization
6. README.md: Full documentation

### Resume Bullets (Pick Your Top 3)
- "Implemented custom Extended Kalman Filter (EKF) in C++ using Eigen, achieving 50% RMSE improvement over raw odometry by fusing IMU and wheel encoder data at 50Hz."
- "Integrated custom state estimator with ROS 2 Nav2 stack, enabling closed-loop autonomous navigation in high-fidelity physics simulator (Isaac Sim) with 95% goal success rate."
- "Designed and tuned process/measurement noise covariance matrices to robustly handle sensor drift and bias, reducing position uncertainty by 60% over 5-minute missions."
- "Developed comprehensive validation framework with quantitative metrics (RMSE, covariance traces) and visual debugging tools (uncertainty ellipses) for real-time filter performance monitoring."

---

## Risk Mitigation

| Risk | Probability | Mitigation |
|------|-------------|-----------|
| Isaac Sim setup issues | Medium | Budget Day 1-2 for troubleshooting; use official tutorials |
| Matrix math bugs (Jacobians wrong) | Medium | Write unit tests; verify dimensions before running |
| ROS 2 timing/sync issues | Medium | Use ROS 2 bag files to playback recorded sensor data offline |
| Nav2 config complexity | High | Copy exact config from Isaac Sim example; don't customize early |
| GPU not powerful enough | Low | Project is mostly CPU; GPU only needed for Isaac Sim rendering |

---

## Stretch Goals (If Ahead of Schedule)

- [ ] Add GPS sensor fusion (when available, update; when unavailable, predict-only)
- [ ] Implement adaptive noise tuning (adjust Q/R based on innovation statistics)
- [ ] Compare against industry-standard `robot_localization` package
- [ ] Create dynamic test scenario (moving obstacles) to stress-test filter
- [ ] Publish to ROS 2 bag file for post-mission analysis

---

## References & Learning Resources

**EKF Theory:**
- "Probabilistic Robotics" by Thrun, Burgard, Fox (Ch. 3-4)
- UDACITY Self-Driving Car Nanodegree: Sensor Fusion lessons
- YouTube: "Extended Kalman Filter" by Prof. Cyrill Stachniss

**ROS 2 & Nav2:**
- NVIDIA Isaac Sim ROS 2 tutorials: https://docs.isaacsim.omniverse.nvidia.com
- ROS 2 Navigation documentation: https://docs.nav2.org
- TF2 coordinate transformation: http://wiki.ros.org/tf2

**Implementation Examples:**
- robot_localization package: https://github.com/cra-ros-pkg/robot_localization
- Eigen documentation: https://eigen.tuxfamily.org

---

## Contact & Support

**Questions or Blocked?**
- Day 1-5 issues: Check Isaac Sim installation + ROS 2 setup
- Day 6-12 issues: Debug matrix dimensions (print shapes) or sensor callback timing
- Day 13+ issues: Enable ROS 2 logging (`--ros-args --log-level DEBUG`) to trace data flow

---

**Version:** 1.0
**Date:** December 30, 2025
**Target Companies:** SpaceX, Skydio, Tesla, Draper Labs, TRI
