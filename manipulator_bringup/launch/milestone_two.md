
cd ~/Desktop/elfanan_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash

source /opt/ros/humble/setup.bash
source ~/ws_moveit/install/setup.bash
source ~/Desktop/elfanan_ws/install/setup.bash

ros2 launch manipulator_bringup milestone_two.launch.py


