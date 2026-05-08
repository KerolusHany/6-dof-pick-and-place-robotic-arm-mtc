# Manipulator Bringup and Manual Control Guide

This document explains how to build the workspace, launch the manipulator simulation, and manually control both the robotic arm and the gripper using ROS 2 topic commands.

---

## 1. Build the Workspace

Open a terminal and run:

```bash
cd ~/Desktop/elfanan_ws
colcon build
source install/setup.bash


2. Launch the Simulation

After building the workspace, launch the manipulator bringup file:

ros2 launch manipulator_bringup milestone_one.launch.py

This command starts the robot simulation along with the required controllers.

3. Arm Control Commands

The robotic arm can be controlled by publishing trajectory commands to the /arm_controller/joint_trajectory topic.

3.1 Home Position
This command moves the arm to the default home position:

ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{
  joint_names: ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'],
  points: [
    {
      positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
      time_from_start: {sec: 3}
    }
  ]
}"


3.2 Pose 1

This command moves the arm to a predefined pose:

ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{
  joint_names: ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'],
  points: [
    {
      positions: [1.57, -0.5, -0.6, 0.5, 0.4, 0.9],
      time_from_start: {sec: 3}
    }
  ]
}"

4. Gripper Control Commands

The gripper can be controlled by publishing commands to the /gripper_controller/joint_trajectory topic.

4.1 Close Gripper

ros2 topic pub --once /gripper_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{
  joint_names: ['pinoin_joint'],
  points: [
    {
      positions: [-0.01],
      time_from_start: {sec: 2}
    }
  ]
}"
4.2 Open Gripper

ros2 topic pub --once /gripper_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{
  joint_names: ['pinoin_joint'],
  points: [
    {
      positions: [0.0],
      time_from_start: {sec: 2}
    }
  ]
}"

5. Summary

This workflow allows you to:

Build the ROS 2 workspace
Launch the manipulator simulation
Move the robotic arm to predefined poses
Open and close the gripper manually from the terminal