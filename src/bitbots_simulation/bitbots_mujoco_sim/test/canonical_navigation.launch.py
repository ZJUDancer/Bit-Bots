"""Minimal symbolic navigation stack for the canonical policy acceptance probe."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def package_file(package, *path):
    return PathJoinSubstitution([FindPackageShare(package), *path])


def include(package, filename, **args):
    return IncludeLaunchDescription(
        AnyLaunchDescriptionSource(package_file(package, "launch", filename)),
        launch_arguments=args.items(),
    )


def generate_launch_description():
    field = "small_division_2026"
    blackboard = "bitbots_parameter_blackboard"
    sim = {"use_sim_time": True}
    return LaunchDescription(
        [
            DeclareLaunchArgument("team", default_value="SymbolicLab"),
            DeclareLaunchArgument("port", default_value="62150"),
            DeclareLaunchArgument("initial_beam", default_value="[-2.0, 0.0, 0.0]"),
            Node(
                package="demo_nodes_cpp",
                executable="parameter_blackboard",
                name="parameter_blackboard",
                parameters=[
                    package_file(blackboard, "config", "fields", field, "config.yaml"),
                    package_file(blackboard, "config", "global_parameters.yaml"),
                    {**sim, "simulation_active": True, "field.name": field},
                ],
            ),
            include(
                "bitbots_macao_vision",
                "piplus_motion_vision.launch",
                port=LaunchConfiguration("port"),
                team=LaunchConfiguration("team"),
                initial_beam=LaunchConfiguration("initial_beam"),
                publish_sparse_line_cloud="true",
                kick="false",
            ),
            include("bitbots_odometry", "odometry.launch", sim="true", imu_frame="base_link"),
            Node(
                package="humanoid_base_footprint",
                executable="base_footprint",
                parameters=[sim, {"support_state_topics": ["walk_support_state"]}],
            ),
            Node(
                package="bitbots_localization",
                executable="localization",
                name="bitbots_localization",
                parameters=[
                    package_file("bitbots_localization", "config", "config.yaml"),
                    {
                        **sim,
                        "ros.odom_frame": "odom",
                        "ros.base_footprint_frame": "base_footprint",
                        "ros.map_frame": "map",
                        "ros.publishing_frame": "localization_raw",
                    },
                ],
            ),
        ]
    )
