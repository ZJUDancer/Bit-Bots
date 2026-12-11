"""Check that the match composition selects a single vision pipeline."""

import importlib.util
from pathlib import Path

import pytest


@pytest.mark.parametrize("mode", ["symbolic", "rgbd"])
def test_vision_mode_selects_one_producer(mode, monkeypatch):
    pytest.importorskip("launch")
    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchContext
    from launch.launch_description_sources import AnyLaunchDescriptionSource
    from launch_ros.actions import Node

    # Exercise this checkout's launch and configuration, not a stale install overlay.
    share = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location("macao_match_launch", share / "launch/macao_match.launch.py")
    match = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(match)
    include = match.include
    includes = {}

    def record_include(package, filename, **arguments):
        includes[package] = (filename, arguments)
        return include(package, filename, **arguments)

    monkeypatch.setattr(match, "include", record_include)
    rgbd = mode == "rgbd"
    context = LaunchContext()
    context.launch_configurations.update(
        match_config=str(share / "config/macao_demo_ours.yaml"),
        vision_mode=mode,
        localization="true",
        path_planning="true",
        behavior="true",
        teamcom="false",
        startup_socket_timeout="42.0",
        socket_timeout="12.0",
        publish_sparse_line_cloud=str(not rgbd).lower(),
    )
    match.compose(context)
    assert ("bitbots_vision" in includes) == rgbd
    assert ("bitbots_ipm" in includes) == rgbd
    if rgbd:
        assert includes["bitbots_ipm"][1]["ball_diameter"] == "0.1894"
    filename, arguments = includes["bitbots_macao_vision"]
    assert arguments["enable_rgbd"] == str(rgbd).lower()
    assert arguments["balance_on_game_stop"] == "true"
    assert arguments["startup_socket_timeout"].perform(context) == "42.0"
    assert arguments["socket_timeout"].perform(context) == "12.0"
    motion_vision = Path(get_package_share_directory("bitbots_macao_vision")) / "launch" / filename
    description = AnyLaunchDescriptionSource(str(motion_vision)).get_launch_description(context)
    context.launch_configurations.update(enable_rgbd=arguments["enable_rgbd"], publish_robot_description="true")
    active_nodes = [
        entity
        for entity in description.entities
        if isinstance(entity, Node) and (entity.condition is None or entity.condition.evaluate(context))
    ]
    # The robot state publisher is now owned by the shared description include.
    assert len(active_nodes) == (0 if rgbd else 1)
