# EKF Filter: Custom C++ State Estimation

## 🎯 Project Summary & Value
This project is a custom implementation of an **Extended Kalman Filter (EKF)** in C++ for state estimation in autonomous navigation. Rather than relying on black-box state estimation libraries, I built the underlying mathematical models from scratch. 

**Why I found this valuable:** 
Building this filter from the ground up solidified my understanding of probabilistic robotics, sensor fusion, and linear algebra. It challenged me to translate complex mathematical concepts into optimized, real-time C++ code, and successfully integrate that logic into the ROS 2 ecosystem. This project demonstrates my ability to tackle low-level autonomous navigation algorithms rather than just acting as a systems integrator.

## 🚀 Features
*   **Custom EKF Implementation:** Hand-written C++ EKF algorithms (ekf.hpp) to estimate position, velocity, and orientation.
*   **ROS 2 Integration:** Seamlessly integrates with the ROS 2 ecosystem as a native node (ekf_state_estimator_node).
*   **Sensor Fusion:** Designed to fuse multiple high-frequency data streams (e.g., IMU via ake_imu_publisher.py).

## 🛠️ Tech Stack
*   **Language:** C++, Python
*   **Framework:** ROS 2
*   **Build System:** CMake / Colcon

## ⚙️ Build and Run

1.  **Clone the workspace:**
    \\ash
    git clone https://github.com/OjasShah64/ekf-filter.git
    cd ekf-filter
    \
2.  **Build the workspace using colcon:**
    \\ash
    colcon build
    \
3.  **Source the setup file:**
    \\ash
    source install/setup.bash
    \
4.  **Run the EKF Node:**
    \\ash
    ros2 run ekf_state_estimator ekf_state_estimator_node
    \