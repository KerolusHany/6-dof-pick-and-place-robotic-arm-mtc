from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_desc = FindPackageShare("fanan_moveit_config")
    pkg_moveit = get_package_share_directory("fanan_moveit_config")

    rviz_config_file = os.path.join(pkg_moveit, "launch", "moveit.rviz")
    ros2_controllers_path = os.path.join(
        pkg_moveit,
        "config",
        "ros2_controllers.yaml"
    )

    robot_description_content = Command([
        "xacro ",
        PathJoinSubstitution([pkg_desc, "config", "manipulator_mtc.urdf.xacro"])
    ])

    moveit_config = (
        MoveItConfigsBuilder("manipulator_description", package_name="fanan_moveit_config")
        .robot_description(file_path="config/manipulator_mtc.urdf.xacro")
        .robot_description_semantic(file_path="config/manipulator.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .to_moveit_configs()
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description_content,
            "use_sim_time": False
        }]
    )

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[
            {"robot_description": robot_description_content},
            ros2_controllers_path
        ]
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager"
        ],
        output="screen"
    )

    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_controller",
            "--controller-manager", "/controller_manager"
        ],
        output="screen"
    )

    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "gripper_controller",
            "--controller-manager", "/controller_manager"
        ],
        output="screen"
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "allow_trajectory_execution": True,
                "moveit_manage_controllers": False,
                "publish_robot_description_semantic": True,
                "use_sim_time": False,
                "planning_plugin": "ompl_interface/OMPLPlanner",
                "capabilities": "move_group/ExecuteTaskSolutionCapability",
            },
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_file],
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": False},
        ],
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

    return LaunchDescription([
        robot_state_publisher,
        control_node,
        joint_state_broadcaster_spawner,

        RegisterEventHandler(
            OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[arm_controller_spawner]
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=arm_controller_spawner,
                on_exit=[gripper_controller_spawner]
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=gripper_controller_spawner,
                on_exit=[move_group_node, rviz_node, loop_node]
            )
        ),
    ])