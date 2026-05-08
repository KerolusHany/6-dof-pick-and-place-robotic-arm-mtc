from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("manipulator_description", package_name="fanan_moveit_config")
        .robot_description(file_path="config/manipulator.urdf.xacro")
        .robot_description_semantic(file_path="config/manipulator.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .to_moveit_configs()
    )

    loop_node = Node(
        package="fanan_mtc",
        executable="mtc_pick_place_loop",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": False}
        ],
    )

    return LaunchDescription([loop_node])