# Manipulator ROS 2 Stack

A complete ROS 2 robotics stack for controlling a 6-DOF manipulator with gripper end-effector. This repository contains the URDF description, MoveIt configuration, task-level planning with MoveIt Task Constructor (MTC), and simulation ready packages.

**Author:** Kerolus Hany  
**Email:** kerolushany8@gmail.com  
**ROS Distribution:** Humble

---

## Table of Contents

- [Project Overview](#project-overview)
- [Workspace Structure](#workspace-structure)
- [System Requirements](#system-requirements)
- [Installation & Setup](#installation--setup)
- [Building the Workspace](#building-the-workspace)
- [Package Descriptions](#package-descriptions)
- [Usage & Launch Files](#usage--launch-files)
- [ROS 2 Nodes](#ros-2-nodes)
- [Video Demonstrations](#video-demonstrations)
- [Control Examples](#control-examples)
- [Troubleshooting](#troubleshooting)

---

## Project Overview

This project provides a complete solution for:

- **Robot Description:** A 6-DOF manipulator with 2-DOF gripper packaged with URDF/XACRO files
- **Motion Planning:** Full MoveIt 2 integration for collision-aware path planning
- **Task Planning:** Advanced task-level planning using MoveIt Task Constructor (MTC)
- **Simulation:** Gazebo integration with ROS 2 Control for realistic simulations
- **Visualization:** RViz configuration for monitoring and planning
- **Pick-and-Place:** Multiple implementations from basic to advanced

---

## Workspace Structure

```
src/
├── manipulator_description/          # Robot URDF definition
│   ├── urdf/
│   │   ├── manipulator.urdf.xacro   # Main robot URDF
│   │   ├── elfanan.urdf              # Alternative URDF
│   │   └── elfnan.csv                # Joint/link specifications
│   ├── meshes/                        # STL mesh files for visualization
│   │   ├── base_link.STL
│   │   ├── link_1.STL through link_6.STL
│   │   ├── pinoin_link.STL            # Gripper base
│   │   ├── tip_left_link.STL          # Left gripper tip
│   │   └── tip_right_link.STL         # Right gripper tip
│   ├── rviz/                          # RViz configuration files
│   ├── worlds/                        # Gazebo world definitions
│   └── CMakeLists.txt, package.xml
│
├── fanan_moveit_config/              # MoveIt 2 Configuration
│   ├── config/
│   │   ├── manipulator_description.srdf    # Semantic robot description
│   │   ├── manipulator.urdf.xacro          # XACRO robot file
│   │   ├── kinematics.yaml                 # IK solver configuration
│   │   ├── joint_limits.yaml               # Joint constraints
│   │   ├── moveit_controllers.yaml         # MoveIt controller config
│   │   ├── ros2_controllers.yaml           # ROS 2 controller config
│   │   ├── pilz_cartesian_limits.yaml      # Cartesian constraints
│   │   ├── sensors_3d.yaml                 # 3D sensor configuration
│   │   └── initial_positions.yaml          # Default joint positions
│   ├── launch/
│   │   ├── demo.launch.py                  # Interactive demo
│   │   ├── move_group.launch.py            # MoveGroup server
│   │   ├── moveit_rviz.launch.py           # RViz visualization
│   │   ├── fake_moveit.launch.py           # Fake controller (no simulation)
│   │   ├── gazebo_moveit.launch.py         # Gazebo + MoveIt integration
│   │   ├── rsp.launch.py                   # Robot State Publisher
│   │   ├── mtc_basic.launch.py             # Basic MTC demo
│   │   ├── mtc_loop.launch.py              # MTC with loop
│   │   └── [other launch files]
│   └── CMakeLists.txt, package.xml
│
├── fanan_mtc/                        # MoveIt Task Constructor Examples
│   ├── src/
│   │   ├── test_movegroup.cpp              # Test arm named targets
│   │   ├── test_gripper.cpp                # Test gripper motion
│   │   ├── hybrid_pick_place.cpp           # Basic pick-place
│   │   ├── hybrid_pick_place_scene.cpp     # Pick-place with planning scene
│   │   ├── simple_pick_place.cpp           # Simple MTC experiment
│   │   ├── mtc_pick_place_basic.cpp        # MTC basic implementation
│   │   ├── mtc_pick_place_loop.cpp         # MTC with loop structure
│   │   └── add_scene.cpp                   # Scene generation utility
│   ├── CMakeLists.txt
│   └── package.xml
│
└── manipulator_bringup/              # Simulation & Control Bringup
    ├── launch/
    │   ├── manipulator_gazebo.launch.py    # Pure Gazebo simulation
    │   ├── milestone_one.launch.py         # Arm control milestone
    │   ├── milestone_two.launch.py         # Advanced control milestone
    │   ├── pick_and_place.launch.py        # Full pick-and-place demo
    │   └── [other launch files]
    ├── config/
    │   ├── controllers.yaml                # Gazebo controller configuration
    │   └── joint_names_elfnan.yaml         # Joint naming configuration
    ├── launch/*.md                         # Documentation for each milestone
    ├── CMakeLists.txt
    └── package.xml
```

---

## System Requirements

### Hardware
- ROS 2 Humble compatible machine (tested on Ubuntu 22.04 LTS)
- Recommended: 4+ GB RAM, Multi-core processor
- Optional: CUDA-capable GPU for faster simulation

### Software
- **ROS 2 Humble** installation
- **MoveIt 2 Humble** with all dependencies
- **Gazebo** (version integrated with ROS 2 Humble)
- **Xacro** - for URDF macro processing
- **Python 3.10+**
- **C++17** compatible compiler

### Key Dependencies
```
- moveit_ros_planning_interface
- moveit_task_constructor_core
- moveit_task_constructor_msgs
- moveit_kinematics
- moveit_planners
- gz_ros2_control
- joint_trajectory_controller
- robot_state_publisher
- xacro
- rviz2
```

---

## Installation & Setup

### Step 1: Install ROS 2 Humble

Follow the official ROS 2 installation guide:  
https://docs.ros.org/en/humble/Installation.html

### Step 2: Install MoveIt 2

```bash
sudo apt-get update
sudo apt-get install ros-humble-moveit
sudo apt-get install ros-humble-moveit-task-constructor
sudo apt-get install ros-humble-gazebo-ros*
```

### Step 3: Clone the Repository

```bash
cd ~/Desktop
git clone <repository-url> elfanan_ws
cd elfanan_ws
```

### Step 4: Source ROS Installation

```bash
source /opt/ros/humble/setup.bash
```

---

## Building the Workspace

### Build All Packages

```bash
cd ~/Desktop/elfanan_ws
colcon build --symlink-install
source install/setup.bash
```

### Build Specific Packages

```bash
# Build only fanan_mtc
colcon build --packages-select fanan_mtc --symlink-install

# Build only manipulator_description
colcon build --packages-select manipulator_description --symlink-install

# Build only fanan_moveit_config
colcon build --packages-select fanan_moveit_config --symlink-install

# Build only manipulator_bringup
colcon build --packages-select manipulator_bringup --symlink-install
```

### Verify Build

```bash
source install/setup.bash
ros2 pkg list | grep -E "fanan|manipulator"
```

---

## Package Descriptions

### 1. `manipulator_description`

**Purpose:** Contains the complete robot description files.

**Contents:**
- `manipulator.urdf.xacro` - Main robot definition with all joints and links
  - 6 revolute joints (joint_1 through joint_6)
  - 1 revolute joint for gripper base (pinoin_joint)
  - 2 prismatic joints for gripper tips (tip_right_joint, tip_left_joint)
  - Gripper tips use mimic joints for synchronized motion
  
- STL mesh files for each link providing 3D visualization
- ROS 2 Control configuration for Gazebo integration
- RViz configuration templates

**Key Features:**
- Complete inertia properties for each link
- Joint limits and dynamics parameters
- Gazebo simulation plugin configuration
- Standard size: ~200mm total reach

---

### 2. `fanan_moveit_config`

**Purpose:** MoveIt 2 configuration package for motion planning.

**Key Files:**
- `manipulator_description.srdf` - Semantic robot description
  - Defines planning groups (arm, gripper, whole body)
  - Collision pairs definition
  - Virtual joints specification
  
- `kinematics.yaml` - Inverse kinematics solver configuration
- `joint_limits.yaml` - Velocity and acceleration limits
- `moveit_controllers.yaml` - MoveIt controller mapping
- `ros2_controllers.yaml` - ROS 2 control configuration

**Launch Files:**
- `demo.launch.py` - Interactive planning demo
- `move_group.launch.py` - MoveGroup planning server only
- `moveit_rviz.launch.py` - RViz with MoveIt plugins
- `fake_moveit.launch.py` - Fake controllers (no real simulation)
- `gazebo_moveit.launch.py` - Full Gazebo + MoveIt integration

---

### 3. `fanan_mtc`

**Purpose:** Advanced task-level planning examples using MoveIt Task Constructor.

**Executables:**

| Node Name | Purpose | Complexity |
|-----------|---------|-----------|
| `test_movegroup` | Tests arm motion groups and named targets | Basic |
| `test_gripper` | Tests gripper opening/closing | Basic |
| `hybrid_pick_place` | Basic pick-and-place without planning scene | Intermediate |
| `hybrid_pick_place_scene` | Pick-place with collision objects, attach/detach | Intermediate |
| `mtc_pick_place_basic` | MTC-based pick-and-place | Advanced |
| `mtc_pick_place_loop` | MTC with loop structure for multiple objects | Advanced |
| `simple_pick_place` | Early MTC experiments | Experimental |
| `add_scene` | Utility to add objects to planning scene | Utility |

**Dependencies:**
- MoveIt Task Constructor framework
- RViz for visualization
- MoveIt planning services

---

### 4. `manipulator_bringup`

**Purpose:** Launch files and configurations for simulation and control.

**Milestones:**

1. **Milestone One:** Basic arm control
   - Launch file: `milestone_one.launch.py`
   - Documentation: `launch/milestone_one.md`
   - Features: Joint trajectory controller for arm motion

2. **Milestone Two:** Advanced arm control
   - Launch file: `milestone_two.launch.py`
   - Documentation: `launch/milestone_two.md`
   - Features: Enhanced control capabilities

3. **Pick and Place:** Full demonstration
   - Launch file: `pick_and_place.launch.py`
   - Documentation: `launch/pick_and_place.md`
   - Features: Complete gripper and arm coordination

**Configuration Files:**
- `controllers.yaml` - Gazebo controller definitions
- `joint_names_elfnan.yaml` - Joint naming conventions

---

## Usage & Launch Files

### Quick Start - MoveIt Demo

Start an interactive planning demo with fake controllers:

```bash
# Terminal 1: Source environment
source /opt/ros/humble/setup.bash
cd ~/Desktop/elfanan_ws
source install/setup.bash

# Terminal 1: Launch MoveIt demo
ros2 launch fanan_moveit_config demo.launch.py
```

This opens RViz with:
- Interactive markers for interactive planning
- Motion planning display
- Trajectory execution simulation

### MoveIt + Gazebo Simulation

Run full simulation with realistic physics:

```bash
# Terminal 1: Launch MoveIt + Gazebo
ros2 launch fanan_moveit_config gazebo_moveit.launch.py

# Terminal 2: Run MoveIt planning server
ros2 launch fanan_moveit_config move_group.launch.py

# Terminal 3: Visualize in RViz
ros2 launch fanan_moveit_config moveit_rviz.launch.py
```

### Basic Pick-and-Place with Planning Scene

```bash
# Terminal 1: Start MoveIt server
ros2 launch fanan_moveit_config fake_moveit.launch.py

# Terminal 2: Run pick-place with scene
ros2 run fanan_mtc hybrid_pick_place_scene
```

This demonstrates:
- Creating planning scene with objects
- Collision checking
- Grasping target objects
- Attaching/detaching objects to gripper

### Advanced Task-Level Pick-and-Place (MTC)

```bash
# Terminal 1: Launch MoveIt + visualization
ros2 launch fanan_moveit_config gazebo_moveit.launch.py

# Terminal 2: Run MTC pick-place
ros2 run fanan_mtc mtc_pick_place_basic
```

### MTC with Loop (Multiple Objects)

```bash
# Terminal 1: Launch MoveIt server
ros2 launch fanan_moveit_config fake_moveit.launch.py

# Terminal 2: Run MTC loop
ros2 run fanan_mtc mtc_pick_place_loop
```

### Test Individual Components

```bash
# Test arm motion groups
ros2 run fanan_mtc test_movegroup

# Test gripper motion
ros2 run fanan_mtc test_gripper

# Add custom objects to scene
ros2 run fanan_mtc add_scene
```

---

## ROS 2 Nodes

### Published Topics

| Topic | Message Type | Publisher | Description |
|-------|--------------|-----------|-------------|
| `/joint_states` | `JointState` | `robot_state_publisher` | Current joint positions/velocities |
| `/tf`, `/tf_static` | `TransformStamped` | `robot_state_publisher` | TF tree transformations |
| `/manipulator_description/joint_trajectory_position_controller/follow_joint_trajectory/result` | `FollowJointTrajectoryActionResult` | Controller | Trajectory execution result |
| `/planning_scene` | `PlanningScene` | MoveGroup | Planning scene update |

### Subscribed Topics

| Topic | Message Type | Subscriber | Description |
|-------|--------------|------------|-------------|
| `/joint_trajectory_position_controller/joint_trajectory` | `JointTrajectory` | Controller | Target joint trajectories |
| `/gripper_controller/gripper_cmd` | `GripperCommand` | Gripper Controller | Gripper open/close commands |

### Services

| Service | Type | Provider | Description |
|---------|------|----------|-------------|
| `/move_group/plan_execution/plan_and_execute` | `moveit_msgs/MotionPlanRequest` | MoveGroup | Plan and execute motion |
| `/move_group/get_planning_scene` | `GetPlanningScene` | MoveGroup | Query planning scene |
| `/move_group/apply_planning_scene` | `ApplyPlanningScene` | MoveGroup | Update planning scene |

### Actions

| Action | Server | Description |
|--------|--------|-------------|
| `/move_group/execute_trajectory` | MoveGroup | Execute planned trajectory |
| `/manipulator_description/joint_trajectory_position_controller/follow_joint_trajectory` | Controller | Follow joint trajectory command |

---

## Video Demonstrations

Watch these video demonstrations to understand the system capabilities:

### 1. MOVIT (Motion Planning & Visualization)

Watch how the manipulator uses MoveIt for motion planning and visualization:

🎥 **[MOVIT System Demonstration](https://youtu.be/lgvviPEI2rM)**

**Topics Covered:**
- Interactive motion planning in RViz
- Collision detection and avoidance
- Trajectory planning visualization
- Real-time simulation
- Planning scene interaction

---

### 2. MTC Pick and Place

Watch the advanced task-level pick-and-place implementation using MoveIt Task Constructor:

🎥 **[MTC Pick and Place Demo](https://youtu.be/fBD3FqGBQRc)**

**Topics Covered:**
- Task-level planning with MTC
- Object detection and grasping
- Gripper coordination
- Pick-and-place execution
- Loop-based multi-object handling
- Error recovery and replanning

---

## Control Examples

### Manual Joint Control via Topic Publish

#### Home Position
```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{
  joint_names: ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'],
  points: [
    {
      positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
      time_from_start: {sec: 3}
    }
  ]
}"
```

#### Open Gripper
```bash
ros2 topic pub --once /pinoin_controller/command std_msgs/msg/Float64MultiArray "{
  data: [0.02]
}"
```

#### Close Gripper
```bash
ros2 topic pub --once /pinoin_controller/command std_msgs/msg/Float64MultiArray "{
  data: [-0.02]
}"
```

### Programmatic Control

#### Using Python with MoveIt

```python
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_launch_description
from moveit.planning_interface import MoveGroupInterface
import rclpy

rclpy.init()
node = rclpy.create_node("move_example")

move_group = MoveGroupInterface(node, group_name="manipulator")

# Plan and execute to named target
move_group.go_to_named_targets("home", wait=True)

# Set target joint values
joint_goal = move_group.get_current_joint_values()
joint_goal[0] = 0.5  # Rotate joint_1
move_group.go(joint_goal, wait=True)

rclpy.shutdown()
```

#### Using C++ with MoveIt

See the example implementations in `fanan_mtc/src/`:
- `test_movegroup.cpp` - Basic joint control
- `hybrid_pick_place.cpp` - Pick-and-place workflow
- `mtc_pick_place_basic.cpp` - Task constructor implementation

---

## Troubleshooting

### Issue: "Package not found" error

**Solution:** Ensure all packages are sourced:
```bash
source /opt/ros/humble/setup.bash
cd ~/Desktop/elfanan_ws
colcon build
source install/setup.bash
```

### Issue: MoveIt planning fails to connect

**Symptoms:** "Cannot connect to MoveGroup" or timeout errors

**Solution:**
1. Ensure MoveGroup server is running:
   ```bash
   ros2 launch fanan_moveit_config move_group.launch.py
   ```
2. Check ROS 2 domain ID:
   ```bash
   echo $ROS_DOMAIN_ID
   ```
3. Verify MoveIt configuration is loaded:
   ```bash
   ros2 service list | grep move_group
   ```

### Issue: Gazebo simulation crashes

**Solution:**
1. Update Gazebo:
   ```bash
   sudo apt-get update
   sudo apt-get install ros-humble-gazebo-*
   ```
2. Reset Gazebo cache:
   ```bash
   rm -rf ~/.gazebo
   ```
3. Launch with verbose output:
   ```bash
   ROS_LOG_LEVEL=debug ros2 launch fanan_moveit_config gazebo_moveit.launch.py
   ```

### Issue: Gripper not moving

**Solution:**
1. Verify gripper joint is in planning group
2. Check mimic joint configuration in XACRO
3. Ensure gripper controller is loaded:
   ```bash
   ros2 control list_controllers
   ```

### Issue: URDF parsing errors

**Symptoms:** "Failed to parse URDF" errors

**Solution:**
1. Check XACRO syntax:
   ```bash
   xacro /path/to/manipulator.urdf.xacro > test.urdf
   ```
2. Validate URDF:
   ```bash
   urdf_to_graphiz test.urdf
   ```
3. Check for undefined properties in XACRO

### Issue: Poor trajectory planning performance

**Solution:**
1. Reduce planning time if very slow:
   ```bash
   move_group.planning_time = 5.0  # seconds
   ```
2. Use faster planner (RRTConnect instead of RRT*)
3. Simplify planning scene (remove unnecessary collision objects)
4. Check joint_limits.yaml for reasonable acceleration limits

### Issue: Collision detection not working

**Solution:**
1. Verify collision pairs in SRDF:
   ```bash
   cat fanan_moveit_config/config/manipulator_description.srdf | grep collision
   ```
2. Ensure planning scene is updated:
   ```bash
   ros2 service call /get_planning_scene \
     moveit_msgs/srv/GetPlanningScene "{}"
   ```
3. Check that objects are added to planning scene correctly

---

## Additional Resources

- **ROS 2 Documentation:** https://docs.ros.org/
- **MoveIt 2 Documentation:** https://moveit.picknik.ai/
- **MoveIt Task Constructor Docs:** https://moveit_task_constructor.readthedocs.io/
- **ROS 2 Humble Migration Guide:** https://docs.ros.org/en/humble/Migration-Guide.html

---

## Contributing

Contributions are welcome! Please follow these guidelines:

1. Test your changes thoroughly
2. Follow ROS 2 naming conventions
3. Document your code with comments
4. Update this README if adding new functionality

---

## License

This project is distributed under the BSD License. See LICENSE file for details.

---

## Support & Contact

For questions, issues, or suggestions:

**Email:** kerolushany8@gmail.com  
**GitHub Issues:** [Project Issues](https://github.com/kerolushany/elfanan_ws/issues)

---

## Changelog

### Version 0.3.0
- Added MTC implementations for advanced task planning
- Integrated Gazebo simulation with ROS 2 Control
- Enhanced gripper control with mimic joints
- Added comprehensive documentation

### Version 0.2.0
- Added milestone demonstrations
- Implemented pick-and-place examples

### Version 0.1.0
- Initial release with basic URDF and MoveIt config

---

## Acknowledgments

- MoveIt Planning Framework
- ROS 2 Community
- Contributors and collaborators

---

**Last Updated:** May 2026  
**Status:** Active Development
