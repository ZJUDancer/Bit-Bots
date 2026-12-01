"""Validate generated feedback message arrays; DDS and motion need separate acceptance."""

import importlib.util
import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from bitbots_mujoco_sim.rcssservermj_piplus import JOINTS, SHOULDER_PITCH_TURNS, joint_feedback
from bitbots_mujoco_sim.rcssservermj_protocol import parse_motion_perception

HAS_ROS = importlib.util.find_spec("rclpy") is not None


@pytest.mark.skipif(not HAS_ROS, reason="Requires built project ROS messages in Linux Pixi")
@pytest.mark.parametrize("with_waist_effort", [False, True])
def test_feedback_preserves_waist_and_separates_animation_turns(with_waist_effort):
    from bitbots_mujoco_sim.rcssservermj_node import RcssServerMotion

    packet = "(time (now 1.5))(quat (n torso_quat)(q 1 0 0 0))"
    packet += "(GYR (n torso_gyro)(rt 0 0 0))(ACC (n torso_acc)(a 0 0 9.81))"
    packet += "".join(f"(HJ (n {joint.sensor})(ax 0)(vx 0)(tau 1))" for joint in JOINTS)
    packet += "(HJ (n q_tj1)(ax 10)(vx 20)" + ("(tau 2)" if with_waist_effort else "") + ")"
    sample = parse_motion_perception(packet)
    peer = SimpleNamespace(_clock=Mock(), _joints=Mock(), _animation_joints=Mock(), _imu=Mock(), imu_frame="base_link")
    RcssServerMotion._publish(peer, sample, *joint_feedback(sample))
    normal = peer._joints.publish.call_args.args[0]
    animation = peer._animation_joints.publish.call_args.args[0]
    assert len(normal.name) == len(normal.position) == len(normal.velocity) == len(JOINTS) + 1
    assert normal.name[-1] == "waist_yaw_joint"
    assert normal.position[-1] == pytest.approx(math.radians(10))
    assert normal.velocity[-1] == pytest.approx(math.radians(20))
    assert len(normal.effort) == (len(normal.name) if with_waist_effort else 0)
    for index, name in enumerate(normal.name):
        assert animation.position[index] == pytest.approx(normal.position[index] + SHOULDER_PITCH_TURNS.get(name, 0.0))
    assert peer._imu.publish.call_args.args[0].header.frame_id == "base_link"
