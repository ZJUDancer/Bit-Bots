from types import SimpleNamespace
from unittest.mock import Mock

from bitbots_rl_motion.handlers import soccer_command_handler
from bitbots_rl_motion.handlers.soccer_command_handler import SoccerCommandHandler
from rclpy.action import GoalResponse
from std_msgs.msg import Bool

from bitbots_msgs.action import Kick


def test_accepted_kick_cannot_restart_after_a_referee_stop(monkeypatch):
    monkeypatch.setattr(soccer_command_handler, "ActionServer", Mock())
    monkeypatch.setattr(soccer_command_handler, "Buffer", Mock())
    monkeypatch.setattr(soccer_command_handler.rclpy, "ok", lambda: True)
    node = Mock()
    node.get_parameter.return_value = SimpleNamespace(value=1)
    handler = SoccerCommandHandler(node, balance_on_game_stop=True)
    assert handler._goal_callback(None) == GoalResponse.REJECT

    handler._game_stop_callback(Bool(data=False))
    assert handler._goal_callback(None) == GoalResponse.ACCEPT
    handler._kick_active = True
    assert handler.is_kick_active()

    handler._game_stop_callback(Bool(data=True))
    assert not handler.is_kick_active()
    assert handler.game_stopped
    assert not handler._build_soccer_cmd().any()
    assert handler._goal_callback(None) == GoalResponse.REJECT
    handler._game_stop_callback(Bool(data=False))
    assert not handler.is_kick_active()
    handle = Mock(is_cancel_requested=False)
    result = handler._execute_kick(handle)
    assert result.result == Kick.Result.ABORTED
    handle.abort.assert_called_once_with(result)
    assert handler._goal_callback(None) == GoalResponse.ACCEPT


def test_kick_requires_fresh_upright_posture_and_no_fall():
    handler = SoccerCommandHandler.__new__(SoccerCommandHandler)
    handler._node = Mock()
    handler._node._robot_state_handler.fall_count = 4
    upright = handler._node._gravity_handler.is_upright

    upright.return_value = True
    assert handler._kick_finished_upright(4)
    assert not handler._kick_finished_upright(3)

    upright.return_value = False
    assert not handler._kick_finished_upright(4)
