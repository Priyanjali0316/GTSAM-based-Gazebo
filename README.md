# GTSAM-Based Robot Navigation in Gazebo

A ROS 2-based robot navigation simulation integrating GTSAM for incremental pose estimation and a point-to-point motion controller. This project explores pose estimation, odometry-based motion tracking, and goal-directed navigation in a Gazebo simulation environment as part of our broader work on **Multi-Robot Rendezvous in an Unknown Environment with Limited Communication**.

## Overview

This project implements a ROS 2 Python node that uses robot odometry and GTSAM to incrementally construct and update a pose graph. The estimated robot poses are used alongside a proportional motion controller to navigate a simulated robot towards a predefined goal.

The implementation serves as a component of our ongoing exploration of multi-robot coordination, position estimation, and navigation in unknown environments with limited communication.

## Features

- ROS 2 integration using Python (`rclpy`)
- Odometry-based robot pose tracking
- Conversion of odometry orientation from quaternion to yaw
- GTSAM-based pose graph construction
- Incremental pose estimation using ISAM2
- Odometry constraints using `BetweenFactorPose2`
- Initial pose constraint using `PriorFactorPose2`
- Point-to-point navigation
- Proportional linear and angular velocity control
- Velocity limiting and heading correction
- Goal detection with automatic stopping

## Technologies Used

- ROS 2
- Gazebo
- Python
- GTSAM
- ISAM2
- `rclpy`
- `geometry_msgs`
- `nav_msgs`

## Working Principle

1. The robot receives odometry data through the `/odom` topic.
2. The robot's position and orientation are extracted from the odometry message.
3. Quaternion orientation is converted into yaw.
4. The robot pose is represented using GTSAM's `Pose2`.
5. A prior factor is added to initialise the pose graph.
6. As the robot moves, relative motion between consecutive poses is calculated.
7. Odometry constraints are added to the GTSAM graph using `BetweenFactorPose2`.
8. ISAM2 incrementally updates the pose graph.
9. A motion controller calculates linear and angular velocities based on the robot's distance and heading towards the goal.
10. The robot stops once it reaches the specified goal tolerance.

## Goal Configuration

The current goal position is defined in the Python script:

```python
self.goal_x = 2.0
self.goal_y = 2.0
```

The goal tolerance and controller parameters can also be modified in the script.

## Repository Structure

```text
GTSAM-based-Gazebo/
│
├── README.md
├── scripts/
│   └── point_to_point_gtsam.py
└── media/
    └── simulation_demo.mp4
```

## Prerequisites

The following are required to run the simulation:

- ROS 2
- Gazebo
- Python 3
- GTSAM Python bindings
- A simulated robot publishing odometry on `/odom`
- A robot accepting velocity commands on `/cmd_vel`

Ensure that the appropriate ROS 2 environment and robot simulation are running before executing the controller.

## Running the Controller

### 1. Start your Gazebo simulation

Launch the Gazebo environment and spawn the robot. Ensure the robot publishes odometry on `/odom` and accepts velocity commands through `/cmd_vel`.

### 2. Source ROS 2

```bash
source /opt/ros/<ros-distro>/setup.bash
```

Replace `<ros-distro>` with your installed ROS 2 distribution.

### 3. Run the Python script

```bash
python3 scripts/point_to_point_gtsam.py
```

## Parameters

The following parameters can be modified in the script:

| Parameter | Description |
|---|---|
| `goal_x` | Target X coordinate |
| `goal_y` | Target Y coordinate |
| `goal_tolerance` | Distance tolerance for reaching the goal |
| `k_linear` | Linear velocity control gain |
| `k_angular` | Angular velocity control gain |
| `max_linear_speed` | Maximum linear velocity |
| `max_angular_speed` | Maximum angular velocity |
| `prior_noise` | Noise model for the initial pose constraint |
| `odom_noise` | Noise model for odometry constraints |

## Simulation Demo

A video demonstrating the simulation and robot navigation is available in the `media/` directory.

## Project Context

This implementation is part of our ongoing project:

**Multi-Robot Rendezvous in an Unknown Environment with Limited Communication**

The broader project investigates robot coordination, navigation in unknown environments, position estimation, obstacle avoidance, and strategies for rendezvous under communication constraints.

## Future Work

- Integration with multi-robot rendezvous strategies
- Exploration of position estimation and localisation improvements
- Coordination between robots under limited communication
- Navigation in unknown environments
- Improved obstacle avoidance and path planning

## Authors

Developed as part of an ongoing robotics research/project initiative.
