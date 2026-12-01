from unittest.mock import Mock

import pytest
from bitbots_rl_motion.handlers import command_handler
from bitbots_rl_motion.handlers.command_handler import CommandHandler
from geometry_msgs.msg import Twist


def test_simulation_command_expires_and_recovers(monkeypatch):
    monotonic = Mock(return_value=10.0)
    monkeypatch.setattr(command_handler, "monotonic", monotonic)
    handler = CommandHandler(Mock(), timeout=0.5)
    stand = [0.0, 0.0, 0.0, 1.0]
    assert handler.has_data()
    assert handler.get_command_with_stop() == pytest.approx(stand)

    drive = Twist()
    drive.linear.x = 0.08
    handler._cmd_vel_callback(drive)
    assert handler.get_command_with_stop() == pytest.approx([0.08, 0.0, 0.0, 0.0])
    assert not handler.get_stop_signal()

    monotonic.return_value = 10.5
    assert handler.get_command_with_stop() == pytest.approx(stand)
    assert handler.get_stop_signal()

    handler._cmd_vel_callback(drive)
    assert not handler.get_stop_signal()
    drive.linear.x = float("nan")
    handler._cmd_vel_callback(drive)
    assert handler.get_command_with_stop() == pytest.approx(stand)


def test_default_handler_still_waits_for_a_command(monkeypatch):
    monotonic = Mock(return_value=10.0)
    monkeypatch.setattr(command_handler, "monotonic", monotonic)
    handler = CommandHandler(Mock())
    assert not handler.has_data()

    drive = Twist()
    drive.linear.x = 0.08
    handler._cmd_vel_callback(drive)
    monotonic.return_value = 20.0
    assert handler.has_data()
    assert handler.get_command() == pytest.approx([0.08, 0.0, 0.0])
