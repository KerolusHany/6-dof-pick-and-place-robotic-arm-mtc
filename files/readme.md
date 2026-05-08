
eft7 two terminals fekol w7da -> dool

cd ~/Desktop/elfanan_ws
source /opt/ros/humble/setup.bash
colcon build 
source install/setup.bash

fe terminal 1

source /opt/ros/humble/setup.bash
source ~/ws_moveit/install/setup.bash
source ~/Desktop/elfanan_ws/install/setup.bash
ros2 launch fanan_moveit_config fake_moveit.launch.py

fe terminal 2

source /opt/ros/humble/setup.bash
source ~/ws_moveit/install/setup.bash
source ~/Desktop/elfanan_ws/install/setup.bash
ros2 launch fanan_moveit_config mtc_loop.launch.py
