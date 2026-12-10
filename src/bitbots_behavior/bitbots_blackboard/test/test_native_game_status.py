"""Exercise the native consumer with real ROS message types and a mocked node clock."""

import json
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")
from bitbots_blackboard.capsules.game_status_capsule import GameStatusCapsule
from game_controller_hsl_interfaces.msg import GameState
from rclpy.time import Time
from std_msgs.msg import String


def make_capsule():
    capsule = object.__new__(GameStatusCapsule)
    capsule._node = Mock()
    capsule._node.get_clock.return_value.now.return_value = Time(seconds=10)
    capsule.stop_pub = Mock()
    capsule.gamestate = GameState(stopped=True)
    capsule.native_state = True
    capsule.native_valid = False
    capsule.native_mode = None
    capsule.native_received = None
    capsule.team_id = 6
    capsule.own_id = 1
    capsule.last_kicking_team = None
    capsule.unpenalized_time = 0.0
    capsule.last_penalty_was_in_place = False
    capsule.last_goal_time = -1.0
    capsule.last_goal_from_us_time = -1.0
    capsule.last_update = 0.0
    return capsule


def message(**changes):
    values = dict(
        valid=True,
        stamp=3.5,
        play_mode="KickOff_Right",
        main_state=3,
        set_play=0,
        kicking_team=7,
        own_score=0,
        rival_score=0,
        stopped=False,
        penalized=False,
        penalized_in_place=False,
    )
    values.update(changes)
    return String(data=json.dumps(values))


def test_native_restart_release_and_no_legacy_override():
    capsule = make_capsule()
    capsule.native_state_callback(message())
    assert capsule.received_gamestate() and not capsule.is_stopped()
    assert capsule.get_kicking_team() == 7 and not capsule.has_kick()
    assert capsule.get_game_phase() is None
    capsule.gamestate_callback(GameState(main_state=4, stopped=True))
    assert capsule.get_main_state() == 3 and not capsule.is_stopped()
    capsule.native_state_callback(message(play_mode="PlayOn", kicking_team=255))
    assert capsule.get_kicking_team() == 255
    assert capsule.last_kicking_team == 7


def test_penalty_and_release_keep_real_off_field_semantics():
    capsule = make_capsule()
    capsule.native_state_callback(message(penalized=True))
    assert capsule.get_is_penalized() and not capsule.get_is_penalized_in_place()
    capsule.native_state_callback(message())
    assert not capsule.get_is_penalized() and not capsule.get_last_penalty_was_in_place()
    assert capsule.get_seconds_since_unpenalized() == 0


@pytest.mark.parametrize(
    "changes",
    [
        {"valid": False},
        {"stopped": "false"},
        {"main_state": 999},
        {"main_state": True},
        {"kicking_team": -1},
        {"stamp": float("nan")},
        {"stamp": True},
        {"play_mode": None},
    ],
)
def test_invalid_state_stops_and_next_valid_state_recovers(changes):
    capsule = make_capsule()
    capsule.native_state_callback(message())
    capsule.native_state_callback(message(**changes))
    assert capsule.is_stopped() and not capsule.received_gamestate()
    assert capsule.stop_pub.publish.call_args.args[0].data is True
    capsule.native_state_callback(message())
    assert not capsule.is_stopped() and capsule.received_gamestate()


@pytest.mark.parametrize("text", ["not json", "[]", '{"valid":true}'])
def test_malformed_state_cannot_enable_behavior(text):
    capsule = make_capsule()
    capsule.native_state_callback(String(data=text))
    assert capsule.is_stopped() and not capsule.received_gamestate()


def test_wall_clock_timeout_and_recovery_without_simulation_clock(monkeypatch):
    capsule = make_capsule()
    monotonic = Mock(return_value=1.0)
    monkeypatch.setattr("bitbots_blackboard.capsules.game_status_capsule.time.monotonic", monotonic)
    capsule.native_state_callback(message())
    monotonic.return_value = 3.0
    capsule.native_watchdog()
    assert capsule.is_stopped() and not capsule.received_gamestate()
    capsule.native_state_callback(message())
    assert not capsule.is_stopped() and capsule.received_gamestate()


def test_unavailable_clocks_fail_explicitly():
    capsule = make_capsule()
    with pytest.raises(RuntimeError, match="does not expose"):
        capsule.get_seconds_remaining()
    with pytest.raises(RuntimeError, match="authoritative kickoff"):
        capsule.get_secondary_seconds_remaining()
