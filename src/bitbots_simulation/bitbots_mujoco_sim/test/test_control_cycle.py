"""Sensor-stamped native control must not reuse a command from another phase."""

import importlib.util
from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

HAS_ROS = importlib.util.find_spec("rclpy") is not None
pytestmark = pytest.mark.skipif(not HAS_ROS, reason="Requires project Linux ROS messages")


def peer():
    return SimpleNamespace(
        _placement_waiting=False,
        _command_epoch_ns=100,
        _latest_sample_ns=200,
        _command_lock=Lock(),
        _commands=Mock(),
        get_logger=lambda: Mock(),
    )


@pytest.mark.parametrize(
    "stamp,waiting,accepted",
    [(100, False, False), (99, False, False), (201, False, False), (200, True, False), (200, False, True)],
)
def test_commands_are_scoped_to_confirmed_placement_and_sensor_window(stamp, waiting, accepted):
    from bitbots_mujoco_sim.rcssservermj_node import RcssServerMotion

    from bitbots_msgs.msg import JointCommand

    p = peer()
    p._placement_waiting = waiting
    msg = JointCommand(joint_names=["l_hip_pitch_joint"], positions=[0.0])
    msg.header.stamp.nanosec = stamp
    RcssServerMotion._on_command(p, msg)
    assert p._commands.update.called == accepted
