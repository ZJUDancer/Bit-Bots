"""Verify the native formation with the referee's goalkeeper jersey."""

from unittest.mock import Mock

import pytest


@pytest.mark.parametrize("size", [3, 4, 5])
def test_formation_reserves_the_goalkeeper_and_assigns_each_field_player_once(size):
    pytest.importorskip("rclpy")
    import numpy as np
    from bitbots_blackboard.capsules.positioning_capsule import Field, InnerPositioningCapsule, Params, Role

    engine = InnerPositioningCapsule()
    field = Field(length=9.0, width=6.0, goal_width=1.8) if size < 5 else Field(length=14.0, width=9.0, goal_width=2.6)
    ball = np.array([0.0, 0.0])
    jerseys = list(range(1, size + 1))
    poses = [[0.01, 0.0, 0.0], [-1.0, 0.0, 0.0], [-3.0, 1.0, 0.0], [-2.0, -1.0, 0.0], [-4.0, -1.0, 0.0]][:size]
    targets = list(engine._compute_formation(ball, field, size, Params()).items())
    assignments = engine._match_assignment(jerseys, poses, targets, ball, [], goalkeeper_id=1)
    roles = {jerseys[index]: role for index, _, role in assignments}
    assert len(roles) == size == len(set(roles.values()))
    assert roles[1] == Role.GOALIE
    assert roles[2] == Role.STRIKER


def test_formation_pose_requires_a_fresh_unpenalized_teammate_with_valid_localization():
    pytest.importorskip("rclpy")
    from bitbots_blackboard.capsules.team_data_capsule import TeamDataCapsule
    from rclpy.clock import ClockType
    from rclpy.time import Time

    from bitbots_msgs.msg import TeamData

    capsule = object.__new__(TeamDataCapsule)
    capsule.time = lambda: Time(seconds=1, clock_type=ClockType.ROS_TIME)
    capsule.data_timeout = 2.0
    capsule.team_pose_max_covariance = 4.0
    pose = TeamData(state=TeamData.STATE_UNPENALIZED)
    pose.header.stamp = Time(seconds=0.5).to_msg()
    assert capsule.has_valid_team_pose(pose)
    pose.robot_position.covariance[0] = 100.0
    assert not capsule.has_valid_team_pose(pose)
    pose.robot_position.covariance[0] = 0.3
    pose.state = TeamData.STATE_PENALIZED
    assert not capsule.has_valid_team_pose(pose)
    pose.state = TeamData.STATE_UNPENALIZED
    pose.header.stamp = Time(seconds=2).to_msg()
    assert not capsule.has_valid_team_pose(pose)


def test_robot_observation_can_arrive_before_localization():
    pytest.importorskip("rclpy")
    from bitbots_blackboard.capsules.world_model_capsule import WorldModelCapsule, WorldModelPositionTFError
    from soccer_vision_3d_msgs.msg import Robot, RobotArray

    capsule = object.__new__(WorldModelCapsule)
    capsule.get_current_position = Mock(side_effect=[WorldModelPositionTFError(), (0.0, 0.0, 0.0)])
    teammate = Robot()
    teammate.bb.center.position.x = 1.0
    observation = RobotArray(robots=[teammate])

    capsule.robot_callback(observation)
    assert not capsule.is_other_robot_close(2.0, 2.0)

    capsule.robot_callback(observation)
    assert capsule.closest_robot_upfield_dist == pytest.approx(1.0)
