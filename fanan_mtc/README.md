# fanan_mtc

This package contains pick-and-place experiments for my manipulator using MoveIt 2.

## Nodes

- `test_movegroup`: tests arm named targets
- `test_gripper`: tests gripper motion
- `hybrid_pick_place`: simple pick and place without planning scene
- `hybrid_pick_place_scene`: pick and place with table, box, attach, and detach
- `simple_pick_place`: early MTC experiment

## Run

```bash
ros2 launch fanan_moveit_config fake_moveit.launch.py
ros2 run fanan_mtc hybrid_pick_place_scene



---

# أهم شيء بعد كده
بعد ما تخلص التنظيف، ابني package كامل:

```bash
cd ~/Desktop/elfanan_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select fanan_mtc
source install/setup.bash