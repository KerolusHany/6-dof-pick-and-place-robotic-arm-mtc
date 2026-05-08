# manipulator_bringup

## Requirements

Make sure you have:

- ROS 2 Humble installed
- `ws_moveit` built
- `elfanan_ws` built
- All required packages sourced correctly

---

## Build the Workspace

Open a terminal and run:

```bash
cd ~/Desktop/elfanan_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash

source /opt/ros/humble/setup.bash
source ~/ws_moveit/install/setup.bash
source ~/Desktop/elfanan_ws/install/setup.bash
ros2 launch manipulator_bringup pick_and_place.launch.py