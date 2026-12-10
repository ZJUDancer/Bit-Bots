"""Run one simulated robot using the native Bit-Bots motion policies and HCM."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include(package, filename, **arguments):
    source = AnyLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(package), "launch", filename]))
    return IncludeLaunchDescription(source, launch_arguments=arguments.items())


def stop_if_component_exits(event, context):
    if not context.is_shutdown:
        # ROS launch stops the other processes and returns a failure on an event-handler error.
        raise RuntimeError(f"{event.process_name} exited unexpectedly with code {event.returncode}")


def generate_launch_description():
    return LaunchDescription(
        [
            RegisterEventHandler(OnProcessExit(on_exit=stop_if_component_exits)),
            DeclareLaunchArgument("host", default_value="127.0.0.1", description="RCSSServerMJ host"),
            DeclareLaunchArgument("port", default_value="60000", description="RCSSServerMJ agent TCP port"),
            DeclareLaunchArgument("team", default_value="BitBots", description="Simulation team name"),
            DeclareLaunchArgument("server_model", default_value="BitBotsPiPlus"),
            DeclareLaunchArgument("initial_beam", default_value="[]"),
            DeclareLaunchArgument("player_number", default_value="1", description="Player number within the team"),
            DeclareLaunchArgument("enable_symbolic_vision", default_value="false"),
            DeclareLaunchArgument("enable_rgbd", default_value="false"),
            DeclareLaunchArgument("startup_socket_timeout", default_value="30.0"),
            DeclareLaunchArgument("socket_timeout", default_value="5.0"),
            DeclareLaunchArgument("publish_clock", default_value="true"),
            DeclareLaunchArgument("kick", default_value="false"),
            DeclareLaunchArgument(
                "balance_on_game_stop",
                default_value="false",
                description="Keep active balance during referee stops. Requires the match GameState adapter.",
            ),
            DeclareLaunchArgument(
                "startup_hold_timeout",
                default_value="10.0",
                description="Maximum seconds to hold the measured spawn pose while waiting for HCM",
            ),
            DeclareLaunchArgument(
                "walk_cmd_vel_timeout",
                default_value="0.5",
                description="Seconds without cmd_vel before the policy requests standing",
            ),
            include(
                "bitbots_animation_server",
                "animation.launch",
                sim="true",
            ),
            include(
                "bitbots_hcm",
                "hcm.launch",
                sim="true",
                balance_on_game_stop=LaunchConfiguration("balance_on_game_stop"),
            ),
            include(
                "bitbots_rl_motion",
                "rl_motion.launch",
                sim="true",
                kick=LaunchConfiguration("kick"),
                walk_cmd_vel_timeout=LaunchConfiguration("walk_cmd_vel_timeout"),
                balance_on_game_stop=LaunchConfiguration("balance_on_game_stop"),
            ),
            include(
                "bitbots_mujoco_sim",
                "rcssservermj.launch",
                host=LaunchConfiguration("host"),
                port=LaunchConfiguration("port"),
                team=LaunchConfiguration("team"),
                server_model=LaunchConfiguration("server_model"),
                initial_beam=LaunchConfiguration("initial_beam"),
                player_number=LaunchConfiguration("player_number"),
                publish_clock=LaunchConfiguration("publish_clock"),
                enable_symbolic_vision=LaunchConfiguration("enable_symbolic_vision"),
                enable_rgbd=LaunchConfiguration("enable_rgbd"),
                startup_socket_timeout=LaunchConfiguration("startup_socket_timeout"),
                socket_timeout=LaunchConfiguration("socket_timeout"),
                startup_hold_timeout=LaunchConfiguration("startup_hold_timeout"),
            ),
        ]
    )
