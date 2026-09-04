# EKF Filter

**Closed-Loop Autonomous Navigation with Custom C++ State Estimation**

This repository contains a custom implementation of an Extended Kalman Filter (EKF) in C++ for state estimation in autonomous navigation systems. It is designed as a ROS 2 package (ekf_state_estimator) that processes sensor data (like IMU) to accurately estimate the robot's state over time.

## ?? Features
*   **Custom EKF Implementation:** Hand-written C++ EKF algorithms (ekf.hpp) without relying on black-box state estimation libraries.
*   **ROS 2 Integration:** Seamlessly integrates with the ROS 2 ecosystem as a native node (ekf_state_estimator_node).
*   **Sensor Fusion:** Designed to fuse multiple high-frequency data streams (e.g., IMU via ake_imu_publisher.py).

## ??? Tech Stack
*   **Language:** C++, Python
*   **Framework:** ROS 2
*   **Build System:** CMake / Colcon

## ?? Build and Run

1.  **Clone the workspace:**
    \\\ash
    git clone https://github.com/OjasShah64/ekf-filter.git
    cd ekf-filter
    \\\

2.  **Build the workspace using colcon:**
    \\\ash
    colcon build
    \\\

3.  **Source the setup file:**
    \\\ash
    source install/setup.bash
    \\\

4.  **Run the EKF Node:**
    \\\ash
    ros2 run ekf_state_estimator ekf_state_estimator_node
    \\\

## ?? Documentation
For a detailed breakdown of the mathematical model, project goals, and state vector definitions, please refer to the [Project Plan](src/ekf_state_estimator/docs/project_plan.md).
