import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import Node

from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    pkg_share = get_package_share_directory("dual_arm_sim_bringup")

    world_frame_publisher = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="world_frame_publisher",
        arguments=["0", "0", "0", "0", "0", "0", "map", "world"],
        parameters=[{"use_sim_time": True}],
    )

    def include(launch_file, **kwargs):
        return IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                os.path.join(pkg_share, "launch", launch_file)
            ),
            launch_arguments=kwargs.items(),
        )

    # -------------------------------------------------
    # UR5 MoveIt Configuration
    # -------------------------------------------------
    ur5_moveit_config = (
        MoveItConfigsBuilder(
            "UR5",
            package_name="ur5_moveit_config",
        ).to_moveit_configs()
    )

    ur5_move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        namespace="ur5",
        name="move_group",
        output="screen",
        parameters=[
            ur5_moveit_config.to_dict(),
            {
                "use_sim_time": True,
                "publish_robot_description_semantic": True,
                "allow_trajectory_execution": True,
                "publish_planning_scene": True,
                "publish_geometry_updates": True,
                "publish_state_updates": True,
                "publish_transforms_updates": True,
                "monitor_dynamics": False,
            },
        ],
    )

    ur5_controller = Node(
        package="dual_arm_controller",
        executable="ur5_controller",
        namespace="ur5",
        output="screen",
        parameters=[
            ur5_moveit_config.to_dict(),
            {"use_sim_time": True},
        ],
    )

    # -------------------------------------------------
    # FR3 MoveIt Configuration
    # -------------------------------------------------
    fr3_moveit_config = (
        MoveItConfigsBuilder(
            "fr3",
            package_name="franka_moveit_config",
        ).to_moveit_configs()
    )

    fr3_move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        namespace="fr3",
        name="move_group",
        output="screen",
        parameters=[
            fr3_moveit_config.to_dict(),
            {
                "use_sim_time": True,
                "publish_robot_description_semantic": True,
                "allow_trajectory_execution": True,
                "publish_planning_scene": True,
                "publish_geometry_updates": True,
                "publish_state_updates": True,
                "publish_transforms_updates": True,
                "monitor_dynamics": False,
            },
        ],
    )

    fr3_controller = Node(
        package="dual_arm_controller",
        executable="fr3_controller",
        namespace="fr3",
        output="screen",
        parameters=[
            fr3_moveit_config.to_dict(),
            {"use_sim_time": True},
        ],
    )

    fr3_differential_ik = Node(
        package="dual_arm_controller",
        executable="differential_ik",
        namespace="fr3",
        output="screen",
        parameters=[
            {"use_sim_time": True},
        ],
    )

    fr3_visual_servoing = Node(
        package="dual_arm_visual_servoing",
        executable="visual_servoing",
        namespace="fr3",
        output="screen",
        parameters=[
            {"use_sim_time": True},
        ],
    )

    robot_control_gui = Node(
        package="dual_arm_gui",
        executable="robot_control_gui",
        output="screen",
        parameters=[
            {"use_sim_time": True},
        ],
    )

    return LaunchDescription([

        # Anchor the shared 'world' frame before the robots
        world_frame_publisher,

        # Gazebo
        include("gazebo.launch.xml"),

        # Robot A (UR5)
        include(
            "ur5.launch.xml",
            namespace="ur5",
            robot_name="UR5",
        ),

        # Robot B (FR3)
        include(
            "fr3.launch.xml",
            namespace="fr3",
            robot_name="FR3",
        ),

        # Objects
        include("object.launch.xml"),

        TimerAction(period=10.0, actions=[
            ur5_move_group,
            fr3_move_group,
        ]),

        TimerAction(period=15.0, actions=[
            ur5_controller,
            fr3_controller,
            fr3_differential_ik,
            fr3_visual_servoing,
            robot_control_gui,
        ]),
    ])