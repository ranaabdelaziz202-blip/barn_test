# BARN Challenge - ASU ROAR Team

This repository contains the ASU ROAR Team's work for the **BARN (Benchmark for Autonomous Robot Navigation) Challenge**.

## About the BARN Challenge
The BARN Challenge is a navigation competition focused on moving a robot through highly cluttered and difficult environments as quickly as possible without collisions. The challenge utilizes the BARN dataset, which consists of 300 pre-generated environments with varying levels of difficulty.

Key objectives:
- **Speed:** Navigate from start to goal in the shortest time.
- **Safety:** Avoid all collisions with obstacles.
- **Robustness:** Handle a wide variety of obstacle configurations.

The competition uses a standard **Clearpath Jackal** robot equipped with a 2D LiDAR.

## Repository Structure

- `barn_slam/`: ROS 2 package for Simultaneous Localization and Mapping.
- `barn_localization/`: ROS 2 package focused on robot localization within the environment.
- `barn_control/`: ROS 2 package for robot control and navigation strategies.
- `mpc/`: Directory containing MATLAB scripts, models, and files related to Model Predictive Control.

## Getting Started

1. **Install Dependencies:**
   Ensure you have ROS 2 (Humble/Jazzy) installed.
   ```bash
   rosdep install --from-paths . --ignore-src -r -y
   ```

2. **Build the Workspace:**
   ```bash
   colcon build
   ```

3. **Run the Simulation:**
   Follow the instructions provided in the official BARN documentation to launch the Jackal robot in the BARN environments.
