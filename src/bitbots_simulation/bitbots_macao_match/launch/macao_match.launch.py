"""Compose the shared simulator client with existing match modules exactly once."""

import math
from dataclasses import asdict
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from bitbots_macao_match.game_state import Identity, integer
from bitbots_macao_match.team_network import team_communication_parameters
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap


def include(package, filename, **arguments):
    source = Path(get_package_share_directory(package)) / "launch" / filename
    return IncludeLaunchDescription(AnyLaunchDescriptionSource(str(source)), launch_arguments=arguments.items())


def compose(context):
    config_path = Path(LaunchConfiguration("match_config").perform(context)).expanduser()
    with config_path.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict) or not isinstance(config.get("identity"), dict):
        raise ValueError("match_config needs an explicit identity mapping; copy and fill macao_match.example.yaml")
    identity = Identity(**config["identity"])
    initial_pose = config.get("initial_pose", [])
    if not isinstance(initial_pose, list) or (
        initial_pose
        and (
            len(initial_pose) != 3
            or not all(
                isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in initial_pose
            )
        )
    ):
        raise ValueError("initial_pose needs an explicit [x, y, yaw radians] placement prior, or []")
    initial_pose = [float(value) for value in initial_pose]
    initial_beam = initial_pose[:2] + [math.degrees(initial_pose[2])] if initial_pose else []
    fieldname = config.get("fieldname")
    if not isinstance(fieldname, str) or not fieldname or Path(fieldname).name != fieldname or ".." in fieldname:
        raise ValueError("Set fieldname to a verified field directory name")
    role = config.get("role")
    if role not in {"goalie", "offense", "defense"}:
        raise ValueError("Set the robot role explicitly")
    position = integer(config.get("position_number"), 0, 2)
    penalty_return_pose = config.get("penalty_return_pose", [])
    if not isinstance(penalty_return_pose, list) or (
        penalty_return_pose
        and (
            len(penalty_return_pose) != 3
            or not all(
                isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                for v in penalty_return_pose
            )
        )
    ):
        raise ValueError("penalty_return_pose needs a rule-defined [x, y, yaw radians] prior, or []")
    penalty_return_pose = [float(value) for value in penalty_return_pose]
    share = Path(get_package_share_directory("bitbots_parameter_blackboard"))
    field_config = share / "config" / "fields" / fieldname / "config.yaml"
    if not field_config.is_file():
        raise ValueError(f"Field configuration does not exist: {field_config}")

    def enabled(name):
        value = LaunchConfiguration(name).perform(context).lower()
        if value not in {"true", "false"}:
            raise ValueError(f"{name} must be true or false")
        return value == "true"

    localization = enabled("localization")
    behavior = enabled("behavior")
    planning = enabled("path_planning")
    sparse = enabled("publish_sparse_line_cloud")
    teamcom = enabled("teamcom")
    protocol = LaunchConfiguration("server_protocol").perform(context)
    native = protocol == "model-only"
    goalkeeper = 0
    if teamcom and identity.players_per_team > 1:
        goalkeeper = integer(config.get("goalkeeper", 1), 1, identity.players_per_team)
        if (role == "goalie") != (identity.player == goalkeeper):
            raise ValueError(f"Robot #{identity.player} must agree with the configured goalkeeper #{goalkeeper}")
    rgbd = LaunchConfiguration("vision_mode").perform(context) == "rgbd"
    if native and rgbd:
        raise ValueError("The model-only server has symbolic vision, not an RGB-D output pipeline")
    if localization and not rgbd and not sparse:
        raise ValueError(
            "Symbolic localization requires explicit publish_sparse_line_cloud:=true; accuracy is unvalidated"
        )
    if behavior and not (localization and planning):
        raise ValueError("Native match behavior requires localization and path_planning; no fake map TF is inserted")
    sim = {"use_sim_time": True}
    actions = [
        Node(
            package="demo_nodes_cpp",
            executable="parameter_blackboard",
            name="parameter_blackboard",
            parameters=[
                str(field_config),
                str(share / "config" / "global_parameters.yaml"),
                str(share / "config" / "game_settings.yaml"),
                {
                    **sim,
                    "simulation_active": True,
                    "field.name": fieldname,
                    "team_id": identity.team_id,
                    "bot_id": identity.player,
                    "team_color": identity.own_player_color,
                    "role": role,
                    "position_number": position,
                },
            ],
        ),
        include(
            "bitbots_macao_vision",
            "piplus_motion_vision.launch",
            host=LaunchConfiguration("host"),
            port=LaunchConfiguration("port"),
            server_model="BitBotsPiPlus" if native else "PiPlus",
            team=identity.team,
            player_number=str(identity.player),
            initial_beam=str(initial_beam),
            publish_clock=LaunchConfiguration("publish_clock"),
            publish_sparse_line_cloud=LaunchConfiguration("publish_sparse_line_cloud"),
            enable_rgbd=str(rgbd).lower(),
            startup_socket_timeout=LaunchConfiguration("startup_socket_timeout"),
            socket_timeout=LaunchConfiguration("socket_timeout"),
            startup_hold_timeout=LaunchConfiguration("startup_hold_timeout"),
            kick=LaunchConfiguration("kick"),
            balance_on_game_stop="true",
        ),
        Node(
            package="bitbots_macao_match",
            executable="game_state_adapter",
            output="screen",
            parameters=[sim, asdict(identity), {"goalkeeper": goalkeeper, "server_protocol": protocol}],
        ),
        include("bitbots_odometry", "odometry.launch", sim="true", imu_frame="base_link"),
        Node(
            package="humanoid_base_footprint",
            executable="base_footprint",
            output="screen",
            parameters=[sim, {"support_state_topics": ["walk_support_state"]}],
        ),
        include("bitbots_head_mover", "head_mover.launch", sim="true"),
        include("bitbots_ball_filter", "ball_filter.launch", sim="true"),
        include("bitbots_robot_filter", "robot_filter.launch", sim="true"),
    ]
    if rgbd:
        ball_diameter = config.get("rgbd_ball_diameter", 0.18)  # HSL Middle: diameter of the server's size 3 ball.
        if (
            isinstance(ball_diameter, bool)
            or not isinstance(ball_diameter, (float, int))
            or not math.isfinite(ball_diameter)
            or ball_diameter <= 0
        ):
            raise ValueError("rgbd_ball_diameter must be the server ball diameter in metres")
        actions.extend(
            [
                include("bitbots_vision", "vision.launch", sim="true"),
                include(
                    "bitbots_ipm", "ipm.launch", sim="true", markers="false", ball_diameter=str(float(ball_diameter))
                ),
            ]
        )
    # Include individual modules instead of teamplayer/highlevel: these would duplicate
    # motion/description or insert a fake map->odom when localization is disabled.
    for flag, package, filename in (
        (localization, "bitbots_localization", "localization.launch"),
        (planning, "bitbots_path_planning", "path_planning.launch"),
        (behavior, "bitbots_body_behavior", "behavior.launch"),
    ):
        if flag:
            arguments = {"sim": "true"}
            if package == "bitbots_localization":
                arguments["macao_native_state"] = str(native).lower()
                arguments["initial_pose"] = str(initial_pose)
                arguments["penalty_return_pose"] = str(penalty_return_pose)
            if package == "bitbots_body_behavior":
                arguments["macao_native_state"] = str(native).lower()
                arguments["authoritative_kickoff_release"] = "true"
                arguments["formation_goalkeeper"] = str(goalkeeper)
            component = include(package, filename, **arguments)
            if package in {"bitbots_body_behavior", "bitbots_localization"}:
                # GameStatusCapsule republishes a derived stop Boolean. Only the
                # wall-clock adapter may own the authoritative HCM stop topic.
                component = GroupAction(
                    [
                        SetRemap(src="game_controller/stop_msg", dst="rcss/derived_game_controller_stop"),
                        component,
                    ]
                )
            actions.append(component)
    if teamcom:
        network = team_communication_parameters(config, identity)
        communication_share = Path(get_package_share_directory("bitbots_team_communication"))
        actions.append(
            Node(
                package="bitbots_team_communication",
                executable="team_comm.py",
                name="team_comm",
                output="screen",
                parameters=[
                    str(communication_share / "config" / "team_communication_config.yaml"),
                    sim,
                    network,
                    {"game_state_source": protocol},
                ],
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("match_config", description="Filled, verified macao_match.example.yaml copy"),
            DeclareLaunchArgument("host", default_value="127.0.0.1"),
            DeclareLaunchArgument("port", default_value="60000"),
            DeclareLaunchArgument("server_protocol", default_value="legacy", choices=["legacy", "model-only"]),
            DeclareLaunchArgument("publish_clock", default_value="true"),
            DeclareLaunchArgument("kick", default_value="false"),
            DeclareLaunchArgument("localization", default_value="false"),
            DeclareLaunchArgument("path_planning", default_value="false"),
            DeclareLaunchArgument("behavior", default_value="false"),
            DeclareLaunchArgument("teamcom", default_value="false"),
            DeclareLaunchArgument("vision_mode", default_value="symbolic", choices=["symbolic", "rgbd"]),
            DeclareLaunchArgument(
                "startup_socket_timeout",
                default_value="30.0",
                description="Seconds to wait for the first complete server feedback",
            ),
            DeclareLaunchArgument(
                "socket_timeout", default_value="5.0", description="Seconds to wait between server packets"
            ),
            DeclareLaunchArgument(
                "startup_hold_timeout",
                default_value="10.0",
                description="Seconds to wait for the first joint command after server feedback",
            ),
            DeclareLaunchArgument("publish_sparse_line_cloud", default_value="false"),
            OpaqueFunction(function=compose),
        ]
    )
